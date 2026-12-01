"""Simulated UHF RFID reader that mirrors the interface of this repository.

Nothing in this file talks to a real reader or to the Mercury API. It is a
Python stand-in with the same operation names, argument formats and
request/response fields as

  * the C++ class ``rfid``            (include/mrfid/rfid.h, src/rfid.cpp)
  * the ROS services in ``srv/``      (AccessReader, InfoTag, MemoryInfo,
                                       MemoryUpdate, epcUpdate)
  * the service handlers              (src/mrfid.cpp)

so that a robot program written against the simulated reader has the same
shape as one written against the real ROS node.

Radio model (deliberately simple, see README.md for the numbers)
---------------------------------------------------------------
Free-space, far-field link budget for a monostatic backscatter reader:

    PL(d)      = 20 log10(4 pi d / lambda)                      [dB]
    G_r(a)     = G_reader + 10 n_r log10(cos a)                 [dBi]
    G_t(b)     = G_tag    + 10 n_t log10(cos b)                 [dBi]
    P_tag      = P_tx + G_r + G_t - L_pol - PL                  [dBm]
    RSSI       = P_tx + 2 G_r + 2 G_t - 2 L_pol - 2 PL + noise  [dBm]

``a`` is the angle between the antenna boresight and the line to the tag,
``b`` the angle between the tag normal and the line to the antenna. A tag
answers when ``P_tag`` reaches its sensitivity and both angles are below 90
degrees; writing needs ``write_margin_db`` more power than reading. The read
range is therefore a consequence of the link budget, not a fixed radius.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

# Memory bank numbers, same order as ``bankNames`` in include/mwlib/mwlib.h.
BANK_RESERVED, BANK_EPC, BANK_TID, BANK_USER = 0, 1, 2, 3
BANK_NAMES = ["Reserved", "EPC", "TID", "User"]

# Index of "GEN2" in ``protocolNames`` (include/mwlib/mwlib.h).
PROTOCOL_GEN2 = 5

# Names under which src/mrfid.cpp advertises the services.
SERVICE_NAMES = {
    "AccessReader": "RFID/RFIDSetUp",
    "MemoryInfo": "RFID/ReadMemory",
    "MemoryUpdate": "RFID/WriteMemory",
    "epcUpdate": "RFID/ChangeEPC",
    "InfoTag": "RFID/ReadTag",
}

SPEED_OF_LIGHT = 299_792_458.0
HEX = set("0123456789abcdefABCDEF")

Pose = Tuple[np.ndarray, np.ndarray]  # (position [m], unit direction)


# --------------------------------------------------------------------------
# Argument formats used by the library (src/mwlib/mwlib.c)
# --------------------------------------------------------------------------
def parse_epc(arg: str) -> Optional[str]:
    """``EPC:<hex>`` -> upper-case hex string, or None (as ``parseEpc``)."""
    if not arg[:4].upper() == "EPC:":
        return None
    body = arg[4:]
    if not body or len(body) % 2 or any(c not in HEX for c in body):
        return None
    return body.upper()


def parse_words(arg: str) -> Optional[List[int]]:
    """``words:1234ABCD`` -> [0x1234, 0xABCD], or None (as ``parseWords``)."""
    if not arg[:6].lower() == "words:":
        return None
    body = arg[6:]
    if len(body) % 4 or any(c not in HEX for c in body):
        return None
    return [int(body[i:i + 4], 16) for i in range(0, len(body), 4)]


def text_to_words(text: str) -> str:
    """ASCII text -> ``words:<hex>`` string, padded with a space to 16 bits.

    Same byte-to-hex conversion as ``tohex`` in src/mrfid.cpp.
    """
    raw = text.encode("ascii")
    if len(raw) % 2:
        raw += b" "
    return "words:" + raw.hex().upper()


def words_to_text(words: Sequence[int]) -> str:
    """16-bit words -> ASCII text, two characters per word.

    This is the conversion ``srvMemoryInfo`` in src/mrfid.cpp applies to fill
    ``memInfo`` (here each word is always printed as four hex digits).
    """
    return "".join(chr(w >> 8) + chr(w & 0xFF) for w in words)


# --------------------------------------------------------------------------
# Tags and link budget
# --------------------------------------------------------------------------
@dataclass
class SimTag:
    """A passive Gen2 tag attached to something in the simulation."""

    epc: str                                  # hex string, e.g. "E2000017A1"
    pose_fn: Callable[[], Pose]               # -> (position, tag normal)
    user: List[int] = field(default_factory=lambda: [0] * 32)   # bank 3
    tid: List[int] = field(default_factory=lambda: [0xE200, 0x3412])
    reserved: List[int] = field(default_factory=lambda: [0] * 4)
    label: str = ""                           # free text, not part of the tag

    def bank(self, bank: int) -> Optional[List[int]]:
        if bank == BANK_USER:
            return self.user
        if bank == BANK_TID:
            return self.tid
        if bank == BANK_RESERVED:
            return self.reserved
        if bank == BANK_EPC:
            # CRC word (not modelled), PC word (EPC length in words), EPC.
            n = len(self.epc) // 4
            epc_words = [int(self.epc[i:i + 4], 16) for i in range(0, 4 * n, 4)]
            return [0x0000, (n << 11) & 0xFFFF] + epc_words
        return None


@dataclass
class LinkParams:
    tx_power_dbm: float = 8.0          # M6e-class readers go from 5 to 31.5
    frequency_khz: int = 865_700       # ETSI lower band channel
    reader_gain_dbi: float = 6.0       # patch antenna, peak
    reader_pattern_exp: float = 2.0    # gain ~ cos^n(angle off boresight)
    tag_gain_dbi: float = 0.0
    tag_pattern_exp: float = 1.0
    polarisation_loss_db: float = 3.0  # circular reader antenna, linear tag
    tag_sensitivity_dbm: float = -10.0
    write_margin_db: float = 3.0       # extra tag power needed to write
    rssi_noise_db: float = 1.0         # std. dev. of Gaussian RSSI noise
    antenna_id: int = 1

    @property
    def wavelength(self) -> float:
        return SPEED_OF_LIGHT / (self.frequency_khz * 1e3)


@dataclass
class Link:
    distance: float
    tag_power_dbm: float   # forward link, power available at the tag
    rssi_dbm: float        # backscatter power at the reader, without noise
    phase_deg: int


def link_budget(p: LinkParams, antenna: Pose, tag: Pose) -> Optional[Link]:
    """Evaluate the model in the module docstring. None if geometrically
    impossible (tag behind the antenna or antenna behind the tag)."""
    a_pos, a_dir = antenna
    t_pos, t_dir = tag
    v = np.asarray(t_pos, float) - np.asarray(a_pos, float)
    d = float(np.linalg.norm(v))
    if d < 1e-6:
        return None
    u = v / d
    cos_a = float(np.dot(a_dir, u))
    cos_b = float(np.dot(t_dir, -u))
    if cos_a <= 1e-3 or cos_b <= 1e-3:
        return None
    lam = p.wavelength
    path_loss = 20.0 * math.log10(4.0 * math.pi * d / lam)
    g_r = p.reader_gain_dbi + 10.0 * p.reader_pattern_exp * math.log10(cos_a)
    g_t = p.tag_gain_dbi + 10.0 * p.tag_pattern_exp * math.log10(cos_b)
    one_way = g_r + g_t - p.polarisation_loss_db - path_loss
    phase = math.degrees((4.0 * math.pi * d / lam) % math.pi)  # 0..180
    return Link(d, p.tx_power_dbm + one_way, p.tx_power_dbm + 2.0 * one_way,
                int(phase))


# --------------------------------------------------------------------------
# Reader with the method names of class ``rfid``
# --------------------------------------------------------------------------
class SimulatedRFID:
    """Mirror of ``class rfid`` (include/mrfid/rfid.h).

    The C++ methods return an int status and fill output pointers. The Python
    methods return the status first, followed by the outputs.
    """

    def __init__(self, antenna_pose_fn: Callable[[], Pose],
                 tags: Sequence[SimTag], params: Optional[LinkParams] = None,
                 seed: int = 0):
        self.antenna_pose_fn = antenna_pose_fn
        self.tags = list(tags)
        self.params = params or LinkParams()
        self.rng = np.random.default_rng(seed)
        self.registered = False     # ``RegReader`` in src/mwlib/mwlib.c
        self.uri = ""

    # -- helpers that have no counterpart in the C++ class -----------------
    def _link(self, tag: SimTag) -> Optional[Link]:
        return link_budget(self.params, self.antenna_pose_fn(), tag.pose_fn())

    def _powered(self, tag: SimTag, margin_db: float = 0.0) -> Optional[Link]:
        link = self._link(tag)
        if link is None:
            return None
        need = self.params.tag_sensitivity_dbm + margin_db
        return link if link.tag_power_dbm >= need else None

    def _select(self, epc_filter: str, margin_db: float = 0.0):
        """Tag addressed by an ``EPC:<hex>`` filter, if it is powered."""
        epc = parse_epc(epc_filter)
        if epc is None:
            return None, None
        for tag in self.tags:
            if tag.epc == epc:
                link = self._powered(tag, margin_db)
                return (tag, link) if link else (None, None)
        return None, None

    def _measured_rssi(self, link: Link) -> int:
        noise = self.rng.normal(0.0, self.params.rssi_noise_db)
        return int(round(link.rssi_dbm + noise))

    def inventory(self) -> List[Tuple[str, int]]:
        """All tags answering right now as (epc, rssi), strongest first.

        Corresponds to the ``read`` command of the Mercury demo program that
        src/mwlib/mwlib.c is based on; ``class rfid`` has no such method.
        """
        if not self.registered:
            return []
        out = []
        for tag in self.tags:
            link = self._powered(tag)
            if link:
                out.append((tag.epc, self._measured_rssi(link)))
        return sorted(out, key=lambda e: -e[1])

    # -- methods of class rfid ----------------------------------------------
    def RFID_Setup(self, argcRFID: int, argvRFID: Sequence[str]) -> int:
        """Connect to the reader. ``argvRFID`` is ``["demo", "<uri>"]``.

        The simulated reader accepts any ``tmr://`` URI.
        """
        if argcRFID < 2 or len(argvRFID) < 2:
            return 0
        if not str(argvRFID[1]).startswith("tmr://"):
            return 0
        self.uri = str(argvRFID[1])
        self.registered = True
        return 1

    def read_Tag(self, epc: str) -> Tuple[int, int, int, int, int, int]:
        """-> (status, rssi, Antenna, Frequency, Phase, Protocol).

        ``epc`` is ``EPC:<hex>`` for one tag or ``NULL`` for the strongest
        tag in range. (The C function ``readTag`` ignores its ``epc``
        argument and reports the first tag the reader returns.)
        """
        if not self.registered:
            return 0, 0, 0, 0, 0, 0
        if epc.strip().upper().startswith("NULL"):
            best = None
            for tag in self.tags:
                link = self._powered(tag)
                if link and (best is None or link.rssi_dbm > best.rssi_dbm):
                    best = link
            link = best
        else:
            _, link = self._select(epc)
        if link is None:
            return 0, 0, 0, 0, 0, 0
        p = self.params
        return (1, self._measured_rssi(link), p.antenna_id, p.frequency_khz,
                link.phase_deg, PROTOCOL_GEN2)

    def read_Memory(self, bank: int, address: int, count: int,
                    epc: str) -> Tuple[int, List[int]]:
        """-> (status, words). Reads ``count`` 16-bit words.

        (The C function ``readMemory`` always reads 6 words.)
        """
        if not self.registered:
            return 0, []
        tag, _ = self._select(epc)
        if tag is None:
            return 0, []
        mem = tag.bank(bank)
        if mem is None or address < 0 or count < 1 \
                or address + count > len(mem):
            return 0, []
        return 1, list(mem[address:address + count])

    def write_Memory(self, bank: int, address: int, Data: str,
                     epc: str) -> int:
        """``Data`` is ``words:<hex>``. Only the User bank is writable here;
        the EPC is changed with ``change_Epc``."""
        if not self.registered:
            return 0
        words = parse_words(Data)
        if not words:
            return 0
        tag, _ = self._select(epc, self.params.write_margin_db)
        if tag is None or bank != BANK_USER:
            return 0
        if address < 0 or address + len(words) > len(tag.user):
            return 0
        tag.user[address:address + len(words)] = words
        return 1

    def change_Epc(self, epc: str, NewEPC: str) -> int:
        """Give the tag selected by ``epc`` the EPC ``NewEPC``.

        Both are ``EPC:<hex>``. The argument meaning follows the names in
        rfid.h and epcUpdate.srv.
        """
        if not self.registered:
            return 0
        new = parse_epc(NewEPC)
        if new is None or len(new) % 4:
            return 0
        if any(t.epc == new for t in self.tags):
            return 0
        tag, _ = self._select(epc, self.params.write_margin_db)
        if tag is None:
            return 0
        tag.epc = new
        return 1


# --------------------------------------------------------------------------
# Request/response types with the fields of srv/*.srv
# --------------------------------------------------------------------------
@dataclass
class AccessReaderRequest:
    argcRFID: int = 2
    addressRFID: str = ""


@dataclass
class AccessReaderResponse:
    status: bool = False


@dataclass
class InfoTagRequest:
    epc: str = ""


@dataclass
class InfoTagResponse:
    rssi: int = 0
    Antenna: int = 0
    Frequency: int = 0
    Phase: int = 0
    Protocol: int = 0
    status: bool = False


@dataclass
class MemoryInfoRequest:
    bank: int = 0
    address: int = 0
    count: int = 0
    epc: str = ""


@dataclass
class MemoryInfoResponse:
    memInfo: str = ""
    status: bool = False


@dataclass
class MemoryUpdateRequest:
    bank: int = 0
    address: int = 0
    Data: str = ""
    epc: str = ""


@dataclass
class MemoryUpdateResponse:
    memUpdate: int = 0
    status: bool = False


@dataclass
class epcUpdateRequest:
    epc: str = ""
    NewEPC: str = ""


@dataclass
class epcUpdateResponse:
    epcUpdate: int = 0
    status: bool = False


class RFIDServices:
    """The five services of src/mrfid.cpp as plain method calls.

    Method names are the handler names in mrfid.cpp; ``SERVICE_NAMES`` gives
    the ROS names they are advertised under.
    """

    def __init__(self, device: SimulatedRFID):
        self.mydevice = device
        self.calls: Dict[str, int] = {n: 0 for n in SERVICE_NAMES.values()}

    def srvRFIDSetUp(self, req: AccessReaderRequest) -> AccessReaderResponse:
        self.calls["RFID/RFIDSetUp"] += 1
        ok = self.mydevice.RFID_Setup(2, ["demo", req.addressRFID])
        return AccessReaderResponse(status=bool(ok))

    def srvInfoTag(self, req: InfoTagRequest) -> InfoTagResponse:
        self.calls["RFID/ReadTag"] += 1
        ok, rssi, ant, freq, phase, proto = self.mydevice.read_Tag(req.epc)
        return InfoTagResponse(rssi, ant, freq, phase, proto, bool(ok))

    def srvMemoryInfo(self, req: MemoryInfoRequest) -> MemoryInfoResponse:
        self.calls["RFID/ReadMemory"] += 1
        ok, words = self.mydevice.read_Memory(req.bank, req.address,
                                              req.count, req.epc)
        return MemoryInfoResponse(words_to_text(words) if ok else "", bool(ok))

    def srvMemoryUpdate(self, req: MemoryUpdateRequest) -> MemoryUpdateResponse:
        self.calls["RFID/WriteMemory"] += 1
        ok = self.mydevice.write_Memory(req.bank, req.address, req.Data,
                                        req.epc)
        return MemoryUpdateResponse(memUpdate=int(ok), status=bool(ok))

    def srvepcUpdate(self, req: epcUpdateRequest) -> epcUpdateResponse:
        self.calls["RFID/ChangeEPC"] += 1
        ok = self.mydevice.change_Epc(req.epc, req.NewEPC)
        return epcUpdateResponse(epcUpdate=int(ok), status=bool(ok))
