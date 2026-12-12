/* zUdpNtrip.ino - RTCM corrections on the network (UDP 2233): the program's to the receiver; the radio's shared for an
   implement's GPS.
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   From the AgOpenGPS AiO v4 Teensy firmware (AgOpenGPS project), as in chriskinal's AOG_Teensy_UM982
   and Balázs Gunics' fork of the AgOpenGPS boards (github.com/gunicsba/agopengps_boards, firmware V4.1).
   Changed by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/

// Where the last corrections on UDP 2233 came from (statusNoteRtcmFrom, zStatus.ino; the page, the Messages): the program,
// or a tractor's module that shares its radio's (below). A tractor's module sends them from its port 2233 and is .126 or
// .120 of this module's subnet (zEthernet.ino): the program never uses those addresses, the modules' own.
static bool ntripFromAModule(const uint8_t* ip, uint16_t port)
{
    return port == AOGNtripPort && ip[0] == Eth_myip[0] && ip[1] == Eth_myip[1] && ip[2] == Eth_myip[2] && (ip[3] == 126 || ip[3] == 120);
}

// One datagram from UDP 2233, if one is there (true then): from loop(), and before each radio message is shared (below)
bool udpNtrip()
{
#ifdef ARDUINO_TEENSY41
  // When ethernet is not running, return directly. parsePacket() will block when we don't
  if (!Ethernet_running)
  {
    return false;
  }

  unsigned int packetLength = Eth_udpNtrip.parsePacket();

  if (packetLength > 0)
  {
    const IPAddress from = Eth_udpNtrip.remoteIP();
    const uint8_t ip[4] = { from[0], from[1], from[2], from[3] };
    // this module's own radio corrections shared on the network (below), if the network gives them back: read and dropped,
    // or its receiver would get each message twice
    const bool own = memcmp(ip, Eth_myip, 4) == 0;
    const bool byModule = !own && ntripFromAModule(ip, Eth_udpNtrip.remotePort());
    // an implement's GPS sends its positions to the program's computer (zImplement.ino): not to a tractor's module
    if (!own && implementMode() && !byModule) implementNoteProgram(ip, false);
    // the sender of a good message is the sender of the datagram it began in (the counter keeps it: zRtcm.h)
    const uint8_t src[5] = { ip[0], ip[1], ip[2], ip[3], (uint8_t)(byModule ? 1 : 0) };
    memcpy(ntripRtcm.srcNow, src, sizeof(src));
    const uint32_t good0 = ntripRtcm.good;
    // Read the datagram in pieces of at most the buffer size, so a datagram larger than
    // Eth_NTRIP_packetBuffer (512) is forwarded whole and never written past the buffer.
    // (AgOpenWeb sends 256-byte datagrams; other senders may send more.)
    unsigned int total = 0;
    while (total < packetLength)
    {
      const int n = Eth_udpNtrip.read(Eth_NTRIP_packetBuffer, sizeof(Eth_NTRIP_packetBuffer));
      if (n <= 0) break;
      total += n;
      if (own) continue;
      if (!rxCkOwns(RXCK_GPS)) SerialGPS->write(Eth_NTRIP_packetBuffer, n);   // (not while the receiver check searches its baud rate)
      statusNoteRtcm((const uint8_t*)Eth_NTRIP_packetBuffer, (uint16_t)n);   // [status] messages, web page (zStatus.ino)
    }
    // the sender is named only for a datagram that held a whole good RTCM message: junk sent to 2233 does not take the name
    if (!own && ntripRtcm.good != good0) statusNoteRtcmFrom(ntripRtcm.srcGood, ntripRtcm.srcGood[4] & 1, ntripRtcm.srcGood[4] & 2);
    return true;
  }
 #endif
  return false;
}

// ---------------------------------------------------------------- the radio's corrections shared on the network
// README "Radio corrections for an implement's GPS". The XBee radio is on the tractor's module; an implement's GPS on the
// same network cable (implement mode, zImplement.ino) takes corrections only from UDP 2233, as the program's NTRIP. So
// the tractor's module sends every whole RTCM message from its radio (RtcmFramer, zRtcm.h: only messages with a good
// checksum) to everyone on its subnet, UDP 2233, from its own port 2233. The implement's module passes them to its
// receiver as it does the program's (udpNtrip above), with any firmware. They are not for the program, which does not
// listen on 2233: so not through progSend (CLAUDE.md, Common Gotchas 16). Not shared:
//  - by an implement's GPS (it sends nothing but its positions);
//  - while RTCM messages from the network (the program's NTRIP) arrive too: the receivers would get two bases. The
//    Messages and the page say so (zStatus.ino, zWeb.ino): NTRIP off in AgOpenWeb while the radio base works. Datagrams
//    to 2233 with no RTCM message in them do not hold it back (statusNtripMessages).
// Counted in shareRtcm, shareHeld, shareFailed (zStatus.ino): messages, bytes, bytes per second; held back; not sent.
// Datagrams waiting on UDP 2233 are read just before each message is shared, so NTRIP that has come in holds it back.
// (The implement's module hears the program's NTRIP itself at the same moment: when NTRIP starts, a radio message just
// before it can still reach the implement, and the two-bases line in the Messages says so.)
static RtcmFramer radioFramer;

FLASHMEM static void rtcmShareFrame(const uint8_t* m, uint16_t len)   // (1 to 2 kB a second: from flash, CLAUDE.md "RAM1 and the stack")
{
    const uint32_t now = millis();
    radioGoodMs = msStamp(now);          // a good message from the radio, in any role: the two-bases warning (zStatus.ino)
#ifdef ARDUINO_TEENSY41
    if (implementMode() || !Ethernet_running) return;   // an implement's GPS shares nothing
    int read = 0;                                        // all that has come in on 2233, read first; 32 at most, so a
    while (read < 32 && udpNtrip()) read++;              // flood cannot hold loop(): then more may wait, so held too
    if (read == 32 || statusNtripMessages(millis())) { shareHeld++; return; }
    // A message the stack takes only in part is not sent: half a message would make the implement's receiver take the
    // start of the next one into it and lose that one too. Nothing of it is left behind: NativeEthernet's beginPacket()
    // starts every datagram afresh (its write offset back to 0), so the next message goes out whole.
    const bool whole = Eth_udpNtrip.beginPacket(Eth_ipDestination, AOGNtripPort) == 1 && Eth_udpNtrip.write(m, len) == len;
    if (!whole || Eth_udpNtrip.endPacket() != 1) { shareFailed++; shareFailedMs = msStamp(now); return; }
    shareRtcm.feed(m, len, now);
#endif
}

// From loop(), with the bytes from the radio (they went to the receiver already). Cut into messages in any role: the
// good ones tell the two-bases warning that a radio base is there; only a tractor's module shares them.
FLASHMEM void rtcmShareRadio(const uint8_t* d, uint16_t n)
{
    radioFramer.feed(d, n, millis(), rtcmShareFrame);
}
