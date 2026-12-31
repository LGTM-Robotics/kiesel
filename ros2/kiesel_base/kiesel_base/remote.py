# The small link between a controller somewhere in the network and the robot (UDP), instead of ROS over Wi-Fi: ROS nodes on both sides
# introduce themselves to each other with thousands of packets, which can block a Wi-Fi router for seconds.
# robot -> PC   beat: the time of base_node, 50 times per second (see base_node.py)
#               got: the word with this number has arrived
# PC -> robot   command: newest beat, number, speeds, sender; without a beat (0) just hello,
#               the number then says whether a controller is there (1) or not (0)
#               word: stop, go or cancel for nav_guard, with a number, repeated until the robot has got it
# Every packet is sent twice, on two lanes: high priority to port 8770, normal priority to port 8771. Wi-Fi handles them in separate
# queues, and one can get stuck. The robot answers on each lane to where the packet came from, so a firewall on the PC lets it in.
import math, select, socket, struct

PORT = 8770                                     # and the next one
LANES = 0xC0, 0x00                              # IP type of service: Wi-Fi queue for voice, normal queue
BEAT, COMMAND = struct.Struct("<4sq"), struct.Struct("<4sqIff")
WORD, GOT = struct.Struct("<4sIIqB"), struct.Struct("<4sII")
WORDS = "stop", "go", "cancel"
MAX_BEAT = 2 ** 31 * 10 ** 9                    # ns, more does not fit into a ROS time
IP_PKTINFO = 8                                  # which of our addresses a packet came to (Linux, not in Python's socket module)


def pack_beat(beat):
    return BEAT.pack(b"KBT3", beat)


def pack_command(beat, number, v, w, sender):
    return COMMAND.pack(b"KCM3", beat, number, v, w) + sender.encode()[:64]


def pack_word(session, number, beat, word):
    """session: a random number of the program, which counts its words from 1"""
    return WORD.pack(b"KWD3", session, number, beat, WORDS.index(word))


def pack_got(session, number):
    return GOT.pack(b"KGT3", session, number)


def unpack(data):
    """-> (kind, contents) or None for anything else"""
    kind, n = data[:4], len(data)
    if kind == b"KBT3" and n == BEAT.size:
        beat = BEAT.unpack(data)[1]
        return ("beat", beat) if 0 < beat < MAX_BEAT else None
    if kind == b"KGT3" and n == GOT.size:
        return "got", GOT.unpack(data)[1:]
    if kind == b"KWD3" and n == WORD.size:
        _, session, number, beat, word = WORD.unpack(data)
        return ("word", (session, number, beat, WORDS[word])) if 0 <= beat < MAX_BEAT and word < len(WORDS) else None
    if kind == b"KCM3" and COMMAND.size <= n <= COMMAND.size + 64:
        _, beat, number, v, w = COMMAND.unpack(data[:COMMAND.size])
        if 0 <= beat < MAX_BEAT and math.isfinite(v) and math.isfinite(w):
            return "command", (beat, number, v, w, data[COMMAND.size:].decode(errors="replace"))


class Link:
    """One socket per lane that never waits: the packets of a stuck lane fill only its own buffer."""

    def __init__(self, port=0):                 # 0 = any free ones, on the PC
        self.socks = []
        for i, lane in enumerate(LANES):
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.setblocking(False)
            s.setsockopt(socket.IPPROTO_IP, socket.IP_TOS, lane)
            s.setsockopt(socket.IPPROTO_IP, IP_PKTINFO, 1)
            s.bind(("", port and port + i))
            self.socks.append(s)

    def receive(self):
        """Waits for packets -> list of (contents, (lane, address, our own address))"""
        got = []
        for s in select.select(self.socks, [], [], 1.0)[0]:
            try:
                data, extra, _, address = s.recvmsg(256, 64)
            except OSError:                         # e.g. the other side has refused an earlier packet
                continue
            here = next((d[4:8] for _, kind, d in extra if kind == IP_PKTINFO), bytes(4))
            got.append((unpack(data), (self.socks.index(s), address, here)))
        return got

    def answer(self, data, to):
        """On the lane and from the address that a packet came to: with cable and Wi-Fi at once it could be the wrong one otherwise."""
        lane, address, here = to
        try:
            self.socks[lane].sendmsg([data], [(socket.IPPROTO_IP, IP_PKTINFO, bytes(4) + here + bytes(4))], 0, address)
        except OSError:                             # stuck lane or no network at the moment: the next one follows soon
            pass

    def send(self, data, host, port):
        """On both lanes"""
        for i, s in enumerate(self.socks):
            try:
                s.sendto(data, (host, port + i))
            except OSError:
                pass
