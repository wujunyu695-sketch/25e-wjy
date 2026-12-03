"""独立心跳：某一条ACK丢失不阻塞后续PING，持续无成功应答才判异常。"""

class Heartbeats:
    def __init__(self, now):
        self.last_ack = now
        self.pending = {}
        self.missed = 0
        self.last_rtt_ms = 0

    def sent(self, sequence, now):
        self.pending[sequence] = now

    def acknowledge(self, packet, now):
        sequence = packet.get('seq')
        if type(sequence) is not int or sequence not in self.pending:
            return False
        sent = self.pending.pop(sequence)
        if packet.get('ok') is True:
            self.last_ack = now
            self.last_rtt_ms = (now - sent) * 1000
        return True

    def expire(self, now, timeout):
        expired = [seq for seq, sent in self.pending.items() if now - sent > timeout]
        for seq in expired: del self.pending[seq]
        self.missed += len(expired)
        return len(expired)
