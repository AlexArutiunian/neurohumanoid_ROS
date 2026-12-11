class ArmReservation:
    # вызывается под общей блокировкой контроллера трекинга
    def __init__(self):
        self.owner = ''

    def acquire(self, reservation_id, tracking):
        if not reservation_id or tracking:
            return False
        if self.owner and self.owner != reservation_id:
            return False
        self.owner = reservation_id
        return True

    def release(self, reservation_id):
        if self.owner != reservation_id or not reservation_id:
            return False
        self.owner = ''
        return True

    def can_track(self):
        return not self.owner
