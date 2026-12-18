#!/usr/bin/env python3
"""Read-only, loopback-only browser sources for the OBS scene."""

import json
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.request import urlopen

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from wrist_preview import OVERLAY

WRIST = (
    """<!doctype html><meta charset="utf-8"><style>
html,body{background:transparent;margin:0;overflow:hidden}canvas{position:absolute;inset:0;width:100%;height:100%}
</style><span hidden id="title"></span><canvas width="960" height="540" id="video"></canvas><canvas id="boxes"></canvas>
<script>
const video=document.querySelector('#video'),boxes=document.querySelector('#boxes'),out=video.getContext('2d');
let stamp=0,last=0;
let pending=0;
async function frame(){
 if(pending>=2)return;
 ++pending;
 const begin=performance.now();
 try {
   const r=await fetch('/frame',{cache:'no-store',signal:AbortSignal.timeout(850)});
   if(!r.ok)throw Error();
   const ts=Number(r.headers.get('X-Stamp')),b=await r.blob();
   if(ts>stamp && b.size && performance.now()-begin<360){
     const im=await createImageBitmap(b);
     if(ts>stamp){out.drawImage(im,0,0,960,540);stamp=ts;last=performance.now()}
     im.close();
   }
 }catch{}
 if(performance.now()-last>800){out.clearRect(0,0,960,540);stamp=0}
 --pending;
}
setInterval(frame,33);
</script>"""
    + OVERLAY
)

SLIDES = """<!doctype html><meta charset="utf-8"><style>
html,body{background:transparent;margin:0;overflow:hidden}img{width:100vw;height:100vh;object-fit:contain;display:block}
</style><img id="image" alt=""><script>
const im=document.querySelector('img');

let seen='',last=0;
function hide(){ im.style.visibility='hidden';seen=''; }
hide();
async function poll(){
 try{
  const r=await fetch('/current?seen='+(document.hidden?'':seen),{cache:'no-store',signal:AbortSignal.timeout(1800)});
  if(!r.ok)throw Error();
  const rev=await r.text();
  if(!rev)hide();
  else if(seen!==rev){
   im.src='/slide/'+rev;await im.decode();im.style.visibility='visible';seen=rev;
  }
  last=Date.now();
 }catch{if(Date.now()-last>2200)hide()}
 setTimeout(poll,260);
}
poll();
</script>"""


class ObsView(Node):
    def __init__(self):
        super().__init__('obs_view')
        self.preview = 'http://127.0.0.1:' + str(self.declare_parameter('preview_port', 8090).value)
        self.deck = 'http://127.0.0.1:' + str(self.declare_parameter('presentation_port', 8091).value)
        self.revision = ''
        self.latest = (0, b'')
        self.watch_until = 0
        self.create_subscription(
            String,
            '/presentation/status',
            self.on_slide,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(
            CompressedImage,
            '/camera/wrist/preview/compressed',
            self.on_frame,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

    def on_slide(self, msg):
        data = json.loads(msg.data)
        visible = data['state'] in ('running', 'paused', 'finished') or data.get('slide', 1) > 1
        self.revision = data['revision'] if visible else ''

    def on_frame(self, msg):
        if time.monotonic() > self.watch_until or not msg.data:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_REDUCED_COLOR_2)
        if frame is not None:
            ok, pic = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 63])
            if ok:
                self.latest = stamp, pic.tobytes()


class Viewer(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    disable_nagle_algorithm = True
    timeout = 5

    def log_message(self, *args):
        pass

    def reply(self, body, mime, stamp=None):
        self.send_response(200)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Type', mime)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cross-Origin-Resource-Policy', 'same-origin')
        if stamp:
            self.send_header('X-Stamp', str(stamp))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.headers.get('Host', '').split(':')[0] not in ('127.0.0.1', 'localhost'):
            return self.send_error(403)
        node = self.server.node
        try:
            if self.path in ('/wrist', '/slides'):
                return self.reply(
                    (WRIST if self.path == '/wrist' else SLIDES).encode(), 'text/html; charset=utf-8'
                )
            if self.path == '/frame':
                node.watch_until = time.monotonic() + 1
                stamp, jpg = node.latest
                if jpg and 0 <= time.time() - stamp < 0.35:
                    return self.reply(jpg, 'image/jpeg', stamp)
                return self.reply(b'', 'image/jpeg')
            if self.path == '/status':
                with urlopen(node.preview + '/status', timeout=0.5) as r:
                    return self.reply(r.read(), 'application/json')
            rev = node.revision
            if re.fullmatch(r'/current\?seen=[a-f0-9]{0,32}', self.path):
                if rev and node.count_publishers('/presentation/status'):
                    # Confirm only a revision the browser actually rendered.
                    with urlopen(node.deck + '/state?' + self.path.split('?')[1], timeout=1) as r:
                        if r.read(40).decode() == rev:
                            return self.reply(rev.encode(), 'text/plain')
                return self.reply(b'', 'text/plain')
            if rev and self.path == '/slide/' + rev:
                with urlopen(node.deck + self.path, timeout=2) as r:
                    return self.reply(r.read(), 'image/png')
            self.send_error(404)
        except OSError:
            self.close_connection = True


def main():
    cv2.setNumThreads(1)
    rclpy.init()
    node = ObsView()
    port = node.declare_parameter('port', 18095).value
    with ThreadingHTTPServer(('127.0.0.1', port), Viewer) as http:
        http.node = node
        threading.Thread(target=http.serve_forever, daemon=True).start()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            http.shutdown()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
