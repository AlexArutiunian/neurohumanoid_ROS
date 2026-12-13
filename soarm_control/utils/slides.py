"""Render one trusted deck once. The audience sees only the current frame."""

import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from tempfile import TemporaryDirectory

PAGE = """<!doctype html><html lang="ru"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Абу · SO-ARM101</title>
<style>
body{margin:0;background:white}img{display:block;width:100vw;height:100dvh;object-fit:contain}
button{position:fixed;right:1em;bottom:1em;background:white;border:1px solid;padding:.65em;font:16px sans-serif}
:fullscreen button,:fullscreen img{cursor:none} :fullscreen button{display:none}
</style>
<img id="slide" alt=""><button>На весь экран</button>
<script>
const slide=document.querySelector('img'), button=document.querySelector('button');
button.onclick=()=>document.documentElement.requestFullscreen().catch(()=>button.textContent='Нажмите F11');
let seen='';
async function poll(){
  try {
    const r=await fetch('/state?seen='+(document.hidden?'':seen),{signal:AbortSignal.timeout(3000)});
    const rev=await r.text();
    if(r.ok && seen!==rev){
      const next=new Image();
      next.src='/slide/'+rev;
      await next.decode();
      slide.src=next.src;
      await slide.decode();
      seen=rev;
    }
  } catch {seen=''}
  setTimeout(poll,300);
}
poll();
</script></html>"""


def render(path):
    from pptx import Presentation
    from pptx.enum.shapes import PP_PLACEHOLDER

    slides = []
    for slide in Presentation(str(path)).slides:
        lines = [
            sh.text.strip()
            for sh in slide.shapes
            if sh.has_text_frame
            and sh.text.strip()
            and not (sh.is_placeholder and sh.placeholder_format.type == PP_PLACEHOLDER.SLIDE_NUMBER)
        ]
        notes = slide.notes_slide.notes_text_frame if slide.has_notes_slide else None
        slides.append(
            dict(title=lines[0] if lines else '', text='\n'.join(lines[1:]), notes=notes.text if notes else '')
        )
    with TemporaryDirectory() as tmp:
        base = Path(tmp)
        subprocess.run(
            [
                'nice',
                '-n',
                '12',
                'libreoffice',
                '-env:UserInstallation=' + (base / 'profile').as_uri(),
                '--headless',
                '--convert-to',
                'pdf',
                '--outdir',
                tmp,
                str(path),
            ],
            check=True,
            timeout=60,
        )
        subprocess.run(
            [
                'nice',
                '-n',
                '12',
                'pdftoppm',
                '-scale-to',
                '1920',
                '-png',
                str(base / (path.stem + '.pdf')),
                str(base / 'page'),
            ],
            check=True,
            timeout=60,
        )
        frames = [p.read_bytes() for p in sorted(base.glob('page-*.png'))]
    if not slides or len(frames) != len(slides):
        raise ValueError('Slide count mismatch. Check for hidden slides.')
    return slides, frames


class Screen(ThreadingHTTPServer):
    frame = ('', b'')
    seen = ('', 0.0)

    def __init__(self, address):
        super().__init__(address, Viewer)
        threading.Thread(target=self.serve_forever, daemon=True).start()

    def visible(self):
        revision, last = self.seen
        return revision == self.frame[0] and time.monotonic() - last < 4


class Viewer(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        revision, frame = self.server.frame
        if self.path == '/':
            mime, data = 'text/html; charset=utf-8', PAGE.encode()
        elif self.path.startswith('/state?seen='):
            if self.path == '/state?seen=' + revision:
                self.server.seen = (revision, time.monotonic())
            mime, data = 'text/plain', revision.encode()
        elif self.path == '/slide/' + revision:
            mime, data = 'image/png', frame
        else:
            return self.send_error(404)
        self.send_response(200)
        self.send_header('Content-Type', mime)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Frame-Options', 'DENY')
        self.end_headers()
        self.wfile.write(data)
