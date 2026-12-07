"""Read only selected CDR payloads from the field recorder's unchunked MCAP."""
from collections import Counter
import struct

MAGIC = b"\x89MCAP0\r\n"
RECORD = struct.Struct("<BQ")
MESSAGE = struct.Struct("<HIQQ")


def select(bag, topics):
    rows = []
    counts = Counter()
    paths = sorted(bag.glob("*.mcap"), key=lambda path: int(path.stem.split("_")[-1]))
    assert paths
    for path in paths:
        with path.open("rb") as stream:
            stream.seek(-len(MAGIC), 2)
            assert stream.read(len(MAGIC)) == MAGIC, f"Unclosed MCAP: {path}"
            stream.seek(0)
            assert stream.read(len(MAGIC)) == MAGIC
            channels = {}
            while header := stream.read(RECORD.size):
                opcode, length = RECORD.unpack(header)
                if opcode == 4:
                    data = stream.read(length)
                    channel, _, size = struct.unpack_from("<HHI", data)
                    channels[channel] = data[8:8 + size].decode()
                elif opcode == 5:
                    channel, _, received, _ = MESSAGE.unpack(stream.read(MESSAGE.size))
                    topic = channels[channel]
                    length -= MESSAGE.size
                    if topic in topics:
                        rows.append((received, topic, stream.read(length)))
                        counts[topic] += 1
                    else:
                        stream.seek(length, 1)
                elif opcode == 6:
                    raise ValueError(f"Expected unchunked MCAP: {path}")
                elif opcode == 15:  # DataEnd
                    break
                else:
                    stream.seek(length, 1)
    # Stable sort by recorder receive timestamp, retaining on-disk order for ties.
    rows.sort(key=lambda row: row[0])
    return rows, counts
