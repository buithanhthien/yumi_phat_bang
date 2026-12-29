"""Dem thoi gian dung cho vat can. Khong phu thuoc ROS de test rieng duoc."""


class ObstacleWait:
    """Duong trong lien tuc clear_time giay thi di tiep. Qua timeout giay ma van vuong thi thoi."""

    def __init__(self, now, clear_time, timeout):
        self.clear_time, self.timeout = clear_time, timeout
        self.since = self.blocked_at = now

    def look(self, now, blocked):
        """Goi deu dan. 'STAY' dung yen tiep, 'GO' di tiep duoc, 'GIVE_UP' thoi khong cho nua."""
        if blocked:
            self.blocked_at = now           # vuong lai thi dem lai tu dau
            return 'GIVE_UP' if now - self.since > self.timeout else 'STAY'
        return 'GO' if now - self.blocked_at >= self.clear_time else 'STAY'
