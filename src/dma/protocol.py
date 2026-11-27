MAGIC = 0xAA
FRAME_LEN = 10
CMD_MOVE = 0x01
CMD_BUTTON = 0x02
CMD_STOP = 0x03
CMD_HEARTBEAT = 0x04

def _xor(data: bytes) -> int:
    x = 0
    for b in data: x ^= b
    return x

def _frame(cmd: int, dx: int = 0, dy: int = 0, buttons: int = 0, seq: int = 0) -> bytes:
    dx = max(-32768, min(32767, int(dx)))
    dy = max(-32768, min(32767, int(dy)))
    body = bytes([
        MAGIC, cmd & 0xFF,
        dx & 0xFF, (dx >> 8) & 0xFF,
        dy & 0xFF, (dy >> 8) & 0xFF,
        buttons & 0xFF, seq & 0xFF,
        0x00,
    ])
    return body + bytes([_xor(body)])

def pack_move(dx: int, dy: int, seq: int) -> bytes:
    return _frame(CMD_MOVE, dx, dy, 0, seq)

def pack_button(mask: int, seq: int) -> bytes:
    return _frame(CMD_BUTTON, 0, 0, mask, seq)

def pack_stop(seq: int) -> bytes:
    return _frame(CMD_STOP, 0, 0, 0, seq)

def pack_heartbeat(seq: int) -> bytes:
    return _frame(CMD_HEARTBEAT, 0, 0, 0, seq)
