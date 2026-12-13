class ArmReservation:
    # вызывается под общей блокировкой контроллера трекинга
    def __init__(self):
        self.owner = ''

    def acquire(self, reservation_id, can_yield):
        if not reservation_id:
            return False
        if self.owner:
            return self.owner == reservation_id
        if not can_yield:
            return False
        self.owner = reservation_id
        return True

    def release(self, reservation_id):
        if self.owner != reservation_id or not reservation_id:
            return False
        self.owner = ''
        return True

    def can_move(self):
        return not self.owner
