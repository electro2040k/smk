#!/usr/bin/env python3
"""VIA build tests (a board with 'via' : '1', e.g. leobog-hi75c-pro), in the patched
uCsim simulator. Skipped for firmware built without VIA.

    SMK_FIRMWARE=build/leobog-hi75c-pro_default_smk.hex \\
        python3 -m unittest discover -s tests -t tests -p test_via.py

What a VIA build changes on USB (src/smk/usb.c, VIA_ENABLE):
  interface 0  VIA raw HID (usage page 0xFF60, usage 0x61), 32-byte reports without a
               report ID: OUT by SET_REPORT on EP0, IN as two 16-byte packets on EP1
  interface 1  the keyboard (report ID 3) with system/consumer/ISP/NKRO, on EP2
"""

import re
import unittest
from pathlib import Path

from sim import Sim, load_symbols, set_address, set_configuration, hid_set_protocol
from test_usb_ep0 import Session

SIM = Sim()

SP, DPL, DPH = 0x81, 0x82, 0x83
EP0CON, IEP0STL, OEP0STL = 0x97, 0x08, 0x02
SLED = 0x9000

REPORT_ID_KEYBOARD = 3
REPORT_ID_ISP = 5

# VIA keycodes (QMK numbering): SMK's board keycodes, SAFE_RANGE + n, show as QK_KB_n
KC_ESC, KC_A, KC_B, KC_TRNS = 0x0029, 0x0004, 0x0005, 0x0001
MO_1 = 0x5221
QK_KB_5 = 0x7E05  # KB_RESET, Fn+Esc on this board

STORE_ADDR = 0xE800  # keymap: two sectors below the settings sector at 0xEC00
MACRO_STORE_ADDR = 0xE400  # macros: the two sectors below the keymap
MACRO_COUNT = 16
MACRO_SIZE = 1008  # 16 slots, 28-byte VIA transfer chunks times 36


def symbols():
    return load_symbols(Path(SIM.firmware).with_suffix(".map"))


def setUpModule():
    reason = SIM.available()
    if reason:
        raise unittest.SkipTest(reason)
    if "via_report" not in symbols():
        raise unittest.SkipTest("firmware built without VIA")


def get_descriptor_iface(desc_type, iface, length=255):
    """GET_DESCRIPTOR addressed to an interface (HID report / HID descriptors)."""
    return [0x81, 0x06, 0x00, desc_type, iface, 0x00, length & 0xFF, length >> 8]


def set_report_output(report_id, iface, length):
    return [0x21, 0x09, report_id, 0x02, iface, 0x00, length & 0xFF, length >> 8]


def parse_config(desc):
    """(interfaces, endpoints) from a configuration descriptor."""
    ifaces, eps, i = [], [], 0
    while i < len(desc):
        length, kind = desc[i], desc[i + 1]
        if kind == 0x04:
            ifaces.append(dict(number=desc[i + 2], cls=desc[i + 5], subclass=desc[i + 6], protocol=desc[i + 7]))
        elif kind == 0x05:
            eps.append(dict(iface=ifaces[-1]["number"], address=desc[i + 2],
                            size=desc[i + 4] | desc[i + 5] << 8))
        i += length
    return ifaces, eps


class Via:
    """A session enumerated far enough for interrupt reports (address + config), with
    the calibrated busy-wait delays stubbed out."""

    def __init__(self):
        self.sym = symbols()
        self.s = Session()
        self.u = self.s.u
        self.u.cmd("set mem rom 0x%x 0x22" % self.sym["delay_us"])  # RET
        self.u.cmd("set mem rom 0x%x 0x22" % self.sym["delay_ms"])
        self.u.cmd("set mem rom 0x%x 0x22" % self.sym["kb_update"])  # no board hardware in these tests
        self.s.setup(set_address(5)).setup(set_configuration(1))
        # the session parks right after init(); main() loads the keymap after that
        self.call("via_init")

    def close(self):
        self.s.finish(EP0CON)
        return self.s

    def call(self, name, dptr=None):
        """Call a firmware function from the NOP sled; it returns onto the sled."""
        sp = self.u.get_sfr(SP)
        self.u.cmd("set mem iram 0x%x 0x%02x" % (sp + 1, SLED & 0xFF))
        self.u.cmd("set mem iram 0x%x 0x%02x" % (sp + 2, SLED >> 8))
        self.u.set_sfr(SP, sp + 2)
        if dptr is not None:
            self.u.set_sfr(DPL, dptr & 0xFF)
            self.u.set_sfr(DPH, dptr >> 8)
        self.u.cmd("pc 0x%x" % self.sym[name])
        self.u.run()  # to the sled's end breakpoint

    def send(self, report):
        """SET_REPORT(Output) to the VIA interface: SETUP, then four 8-byte packets."""
        report = list(report) + [0] * (32 - len(report))
        self.s.setup(set_report_output(0, 0, 32))
        for i in range(0, 32, 8):
            self.s.out(report[i:i + 8])

    def pending(self):
        return self.u.get_xram(self.sym["via_pending"])[0]

    def reply(self):
        """Run via_task() and return the reply it sent (both EP1 packets, joined)."""
        before = len(self.ep_reports(1))
        self.call("via_task")
        packets = self.ep_reports(1)[before:]
        assert [len(p) for p in packets] == [16, 16], packets
        return packets[0] + packets[1]

    def command(self, *report):
        self.send(report)
        return self.reply()

    def ep_reports(self, ep):
        return [[int(x, 16) for x in m.split()]
                for m in re.findall(r"\[SIE\] EP%d IN \d+ bytes:((?: [0-9a-f]{2})*)" % ep,
                                    self.u.stderr_text())]

    def rom(self, addr, n):
        out = self.u.cmd("dump rom 0x%x 0x%x" % (addr, addr + n - 1))
        vals = []
        for line in out.splitlines():
            m = re.match(r"\s*0x[0-9a-fA-F]+\s+((?:[0-9a-fA-F]{2} )+)", line)
            if m:
                vals += [int(x, 16) for x in m.group(1).split()]
        return vals[:n]

    def keycode(self, layer, row, col):
        r = self.command(0x04, layer, row, col)
        return r[4] << 8 | r[5]

    def play_macro(self, slot):
        """Queue macro `slot`, run it, and return the keyboard-interface reports it sent."""
        before = len(self.ep_reports(2))
        self.call("via_macro_request", dptr=slot)
        self.call("via_macro_task")
        return self.ep_reports(2)[before:]


class TestDescriptors(unittest.TestCase):
    def test_interfaces_and_endpoints(self):
        out = SIM.control_in([0x80, 0x06, 0x00, 0x02, 0x00, 0x00, 0xFF, 0x00])
        ifaces, eps = parse_config(SIM.reassemble(out))
        self.assertEqual(ifaces, [
            dict(number=0, cls=3, subclass=0, protocol=0),  # VIA
            dict(number=1, cls=3, subclass=1, protocol=1),  # boot keyboard + the rest
        ])
        self.assertEqual(eps, [dict(iface=0, address=0x81, size=16), dict(iface=1, address=0x82, size=64)])

    def test_via_report_descriptor(self):
        desc = SIM.reassemble(SIM.control_in(get_descriptor_iface(0x22, 0)))
        self.assertEqual(desc[:5], [0x06, 0x60, 0xFF, 0x09, 0x61], "usage page 0xFF60, usage 0x61")
        self.assertNotIn(0x85, desc, "the VIA interface must not use report IDs")
        self.assertEqual(desc.count(0x95), 2)
        self.assertEqual([desc[i + 1] for i, b in enumerate(desc) if b == 0x95], [32, 32])

    def test_keyboard_interface_carries_keyboard_and_isp(self):
        # the SIE model logs 16 EP0 packets at most, less than this descriptor: take its
        # length from the HID descriptor and its bytes from ROM
        hid = SIM.reassemble(SIM.control_in(get_descriptor_iface(0x21, 1)))
        length = hid[7] | hid[8] << 8
        v = Via()
        try:
            desc = v.rom(v.sym["hid_report_desc_extra"], length)
        finally:
            v.close()
        sent = SIM.reassemble(SIM.control_in(get_descriptor_iface(0x22, 1)))
        self.assertEqual(sent, desc[:len(sent)], "what goes out on EP0 is the descriptor")
        self.assertEqual(desc[:6], [0x05, 0x01, 0x09, 0x06, 0xA1, 0x01], "starts with the keyboard collection")
        ids = [desc[i + 1] for i, b in enumerate(desc[:-1]) if b == 0x85]
        self.assertEqual(ids[0], REPORT_ID_KEYBOARD)
        self.assertIn(REPORT_ID_ISP, ids, "sinowisp looks for the ISP report on interface 1")


class TestViaProtocol(unittest.TestCase):
    def setUp(self):
        self.v = Via()

    def tearDown(self):
        self.v.close()

    def test_report_is_queued_for_the_main_loop(self):
        self.v.send([0x01])
        self.assertEqual(self.v.pending(), 1)
        self.assertEqual(self.v.s.u.get_xram(self.v.sym["via_report"], 2), [0x01, 0x00])

    def test_protocol_version(self):
        r = self.v.command(0x01)
        self.assertEqual(r[:3], [0x01, 0x00, 0x0C])
        self.assertEqual(self.v.pending(), 0)

    def test_layer_count(self):
        self.assertEqual(self.v.command(0x11)[:2], [0x11, 4])

    def test_compiled_keymap(self):
        self.assertEqual(self.v.keycode(0, 0, 0), KC_ESC)
        self.assertEqual(self.v.keycode(0, 5, 9), MO_1)       # Fn
        self.assertEqual(self.v.keycode(1, 0, 0), QK_KB_5)    # KB_RESET -> VIA custom keycode 5
        self.assertEqual(self.v.keycode(2, 0, 0), KC_TRNS)    # beyond the compiled layers

    def test_set_keycode_changes_lookup_and_saves(self):
        self.v.command(0x05, 0, 0, 0, KC_A >> 8, KC_A & 0xFF)
        self.assertEqual(self.v.keycode(0, 0, 0), KC_A)
        # saved: the header, then the keymap, big-endian
        rom = self.v.rom(STORE_ADDR, 10)
        self.assertEqual(rom[:6], [ord('V'), ord('I'), 1, 4, 6, 15], rom)
        self.assertEqual(rom[8:10], [KC_A >> 8, KC_A & 0xFF], rom)

    def test_custom_keycode_round_trip(self):
        self.v.command(0x05, 0, 1, 0, QK_KB_5 >> 8, QK_KB_5 & 0xFF)
        self.assertEqual(self.v.keycode(0, 1, 0), QK_KB_5)

    def test_buffer_read_matches_keycodes(self):
        r = self.v.command(0x12, 0x00, 0x00, 28)
        self.assertEqual(r[4:6], [KC_ESC >> 8, KC_ESC & 0xFF])
        self.assertEqual(r[6:8], [0x00, 0x00])  # (0,0,1) is no key

    def test_buffer_write_saves_after_last_part(self):
        total = 4 * 6 * 15 * 2
        # a part that does not end the buffer: no save yet
        self.v.command(0x13, 0x00, 0x00, 2, KC_B >> 8, KC_B & 0xFF)
        self.assertEqual(self.v.rom(STORE_ADDR, 2), [0xFF, 0xFF], "no save before the last part")
        # the last part
        self.v.command(0x13, (total - 2) >> 8, (total - 2) & 0xFF, 2, 0x00, 0x01)
        rom = self.v.rom(STORE_ADDR, 10)
        self.assertEqual(rom[8:10], [KC_B >> 8, KC_B & 0xFF], rom)

    def test_reset_restores_compiled_keymap(self):
        self.v.command(0x05, 0, 0, 0, KC_A >> 8, KC_A & 0xFF)
        self.v.command(0x06)
        self.assertEqual(self.v.keycode(0, 0, 0), KC_ESC)

    def test_matrix_state_reports_pressed_key(self):
        matrix = self.v.sym["matrix"]
        self.v.u.cmd("set mem xram 0x%x 0x%02x" % (matrix + 9, 1 << 5))  # row 5, col 9 (Fn)
        r = self.v.command(0x02, 0x03)
        rows = [r[2 + 2 * i] << 8 | r[3 + 2 * i] for i in range(6)]
        self.assertEqual(rows, [0, 0, 0, 0, 0, 1 << 9])

    def test_unknown_command_is_unhandled(self):
        self.assertEqual(self.v.command(0x07, 1, 2)[0], 0xFF)  # channel 1: not this board's
        self.assertEqual(self.v.command(0x0B)[0], 0xFF)        # bootloader jump

    # Lighting menu (channel 0): 1 effect (0-14), 2 brightness, 3 speed, 4 colour, 5 knob light; one byte each
    def test_lighting_set_then_get(self):
        for value_id, value in [(1, 14), (1, 3), (2, 200), (3, 9), (4, 8), (5, 0), (5, 1)]:
            self.assertEqual(self.v.command(0x07, 0, value_id, value)[0], 0x07)
            self.assertEqual(self.v.command(0x08, 0, value_id)[:4], [0x08, 0, value_id, value])

    def test_lighting_rejects_out_of_range(self):
        for value_id, value in [(1, 15), (3, 0), (3, 17), (4, 9), (5, 2), (6, 0)]:
            self.assertEqual(self.v.command(0x07, 0, value_id, value)[0], 0xFF, (value_id, value))

    def test_lighting_save_is_handled(self):
        self.assertEqual(self.v.command(0x09, 0)[0], 0x09)

    def test_second_report_while_busy_stalls(self):
        self.v.send([0x01])
        self.v.s.setup(set_report_output(0, 0, 32))
        ep0con = self.v.u.get_sfr(EP0CON)
        self.assertEqual(ep0con & (IEP0STL | OEP0STL), IEP0STL | OEP0STL)


class TestMacros(unittest.TestCase):
    def setUp(self):
        self.v = Via()

    def tearDown(self):
        self.v.close()

    def put(self, offset, data):
        self.v.command(0x0F, offset >> 8, offset & 0xFF, len(data), *data)

    def get(self, offset, size):
        return self.v.command(0x0E, offset >> 8, offset & 0xFF, size)

    def key_events(self, reports):
        for r in reports:
            self.assertEqual(len(r), 9, reports)
            self.assertEqual(r[0], REPORT_ID_KEYBOARD, reports)
        return [(r[1], r[3:9]) for r in reports]

    def test_count_and_buffer_size(self):
        self.assertEqual(self.v.command(0x0C)[:2], [0x0C, MACRO_COUNT])
        self.assertEqual(self.v.command(0x0D)[:3], [0x0D, MACRO_SIZE >> 8, MACRO_SIZE & 0xFF])

    def test_buffer_starts_empty(self):
        r = self.get(0, 4)
        self.assertEqual(r[:8], [0x0E, 0x00, 0x00, 4, 0, 0, 0, 0])

    def test_get_clamps_at_the_end_of_the_buffer(self):
        self.put(MACRO_SIZE - 3, [0x11, 0x22, 0x00])
        r = self.get(MACRO_SIZE - 3, 28)
        self.assertEqual(r[:8], [0x0E, 0x03, 0xED, 28, 0x11, 0x22, 0x00, 0])

    def test_write_is_saved_after_via_sentinel_is_cleared(self):
        self.put(MACRO_SIZE - 1, [0xFF])  # VIA marks the buffer being written
        self.assertEqual(self.v.rom(MACRO_STORE_ADDR, 2), [0xFF, 0xFF], "no save while writing")
        self.put(0, [ord("h"), ord("i"), ord("!"), 0])
        self.assertEqual(self.get(0, 4)[4:8], [ord("h"), ord("i"), ord("!"), 0])
        self.assertEqual(self.v.rom(MACRO_STORE_ADDR, 2), [0xFF, 0xFF], "still no save")
        self.assertEqual(self.v.play_macro(0), [], "the sentinel disables playback")

        self.put(MACRO_SIZE - 1, [0])  # finished: write the whole record
        rom = self.v.rom(MACRO_STORE_ADDR, 12)
        self.assertEqual(rom[:8], [ord("V"), ord("M"), 1, MACRO_COUNT,
                                   MACRO_SIZE >> 8, MACRO_SIZE & 0xFF, 0xF2, 0x00])
        self.assertEqual(rom[8:12], [ord("h"), ord("i"), ord("!"), 0])

    def test_macro_reset_clears_macros_and_keeps_keymap(self):
        self.v.command(0x05, 0, 0, 0, KC_A >> 8, KC_A & 0xFF)
        self.put(0, [ord("h"), ord("i"), 0])
        self.assertEqual(self.v.command(0x10)[0], 0x10)
        self.assertEqual(self.get(0, 3)[4:7], [0, 0, 0])
        self.assertEqual(self.v.rom(MACRO_STORE_ADDR, 8),
                         [ord("V"), ord("M"), 1, MACRO_COUNT, MACRO_SIZE >> 8, MACRO_SIZE & 0xFF, 0, 0])
        self.assertEqual(self.v.keycode(0, 0, 0), KC_A)
        keyrom = self.v.rom(STORE_ADDR, 10)
        self.assertEqual(keyrom[:6], [ord("V"), ord("I"), 1, 4, 6, 15])
        self.assertEqual(keyrom[8:10], [KC_A >> 8, KC_A & 0xFF])

    def test_eeprom_reset_clears_keymap_and_macros(self):
        self.v.command(0x05, 0, 0, 0, KC_A >> 8, KC_A & 0xFF)
        self.put(0, [ord("h"), 0])
        self.v.command(0x0A)
        self.assertEqual(self.v.keycode(0, 0, 0), KC_ESC)
        self.assertEqual(self.get(0, 3)[4:7], [0, 0, 0])

    def test_macro_record_reloads_and_corrupt_record_falls_back_empty(self):
        self.put(0, [ord("h"), ord("i"), 0])
        self.v.call("via_init")
        self.assertEqual(self.get(0, 3)[4:7], [ord("h"), ord("i"), 0])
        self.v.u.cmd("set mem rom 0x%x 0x00" % (MACRO_STORE_ADDR + 8))  # corrupt 'h', checksum fails
        self.v.call("via_init")
        self.assertEqual(self.get(0, 3)[4:7], [0, 0, 0])

    def test_playback_sends_ascii_taps_and_parses_delays(self):
        # "A", delay 2|, "B", tap KC_2, then a delay ending at the end of the stream
        stream = [ord("A"), 0x01, 0x04, ord("2"), ord("|"),
                  ord("B"), 0x01, 0x01, 0x1F,
                  0x01, 0x04, ord("3")]
        self.put(0, stream)
        self.assertEqual(self.key_events(self.v.play_macro(0)), [
            (0, [0x04, 0, 0, 0, 0, 0]),
            (0, [0, 0, 0, 0, 0, 0]),
            (0, [0x05, 0, 0, 0, 0, 0]),
            (0, [0, 0, 0, 0, 0, 0]),
            (0, [0x1F, 0, 0, 0, 0, 0]),
            (0, [0, 0, 0, 0, 0, 0]),
        ])

    def test_playback_down_and_up_hold_a_modifier(self):
        stream = [0x01, 0x02, 0xE0, ord("a"), 0x01, 0x03, 0xE0]
        self.put(0, stream)
        self.assertEqual(self.key_events(self.v.play_macro(0)), [
            (0x01, [0, 0, 0, 0, 0, 0]),
            (0x01, [0x04, 0, 0, 0, 0, 0]),
            (0x01, [0, 0, 0, 0, 0, 0]),
            (0x00, [0, 0, 0, 0, 0, 0]),
        ])

    def test_slots_are_terminated_streams_and_ascii_shifts_work(self):
        # slot 0 empty, slot 1 "h", slot 2 "!", slots 3.. empty
        self.put(0, [0, ord("h"), 0, ord("!"), 0])
        self.assertEqual(self.v.play_macro(0), [])
        self.assertEqual(self.key_events(self.v.play_macro(1)), [
            (0, [0x0B, 0, 0, 0, 0, 0]),
            (0, [0, 0, 0, 0, 0, 0]),
        ])
        self.assertEqual(self.key_events(self.v.play_macro(2)), [
            (0x02, [0, 0, 0, 0, 0, 0]),
            (0x02, [0x1E, 0, 0, 0, 0, 0]),
            (0x02, [0, 0, 0, 0, 0, 0]),
            (0x00, [0, 0, 0, 0, 0, 0]),
        ])
        self.assertEqual(self.v.play_macro(3), [])
        self.assertEqual(self.v.play_macro(MACRO_COUNT), [], "no slot past the count")


class TestBoot(unittest.TestCase):
    def test_main_loads_keymap_before_the_main_loop(self):
        from devices import Air60Sim  # generic boot-to-main-loop driver
        kb = Air60Sim(SIM.firmware)
        try:
            kb.boot(usb=True)  # stops at the main loop's first kb_update_switches()
            keymap = kb._xdata_static("via", "via_keymap")
            self.assertEqual(kb.get_xram(keymap, 2), [KC_ESC >> 8, KC_ESC & 0xFF])
        finally:
            kb.close()


class TestStack(unittest.TestCase):
    def test_via_paths_stay_within_the_stack(self):
        """The real main loop answers VIA commands (one of them saving to flash) while
        the USB interrupt receives them, then the deepest USB ISR nests over the main
        loop; the stack's high-water mark must stay below its top."""
        from devices import Air60Sim  # generic boot / stack-paint helpers
        kb = Air60Sim(SIM.firmware)
        try:
            kb.boot(usb=True)
            kb.paint_stack()
            kb.mark_usb_configured()
            loop = kb._a("kb_update_switches")

            def irq(usbif1=0, usbif2=0, data=None):
                if data is not None:
                    kb.cmd(SIM._set_xram(SIM.EP0_OUT_BUF, data))
                    kb.set_sfr(SIM.OEP0CNT, len(data))
                    kb.set_sfr(EP0CON, kb.get_sfr(EP0CON) & ~0x01)  # the SIE took the packet
                if usbif2:
                    kb.set_sfr(SIM.USBIF2, usbif2)
                if usbif1:
                    kb.set_sfr(SIM.USBIF1, usbif1)
                kb.brk(loop)
                kb.run()  # the ISR fires, then the main loop comes round again
                kb.cmd("delete")

            def command(*report):
                report = list(report) + [0] * (32 - len(report))
                kb.cmd(SIM._set_xram(SIM.EP0_OUT_BUF, set_report_output(0, 0, 32)))
                irq(usbif1=0x10)
                for i in range(0, 32, 8):
                    irq(usbif2=0x10, data=report[i:i + 8])
                for _ in range(3):  # main-loop passes: via_task answers (and saves)
                    kb.brk(loop)
                    kb.run()
                    kb.cmd("delete")

            command(0x02, 0x03)                                  # matrix state
            command(0x05, 0, 0, 0, KC_A >> 8, KC_A & 0xFF)       # set keycode -> flash save
            kb.nest_usb_descriptor()
            peak = kb.stack_highwater()
            cap = Air60Sim.STACK_TOP - kb.stack_base
            serr = kb.stderr_text()
            saved = kb.get_xram(kb._xdata_static("via", "via_keymap"), 2)
            rom = kb.cmd("dump rom 0x%x 0x%x" % (STORE_ADDR, STORE_ADDR + 1))
        finally:
            kb.close()
        self.assertNotIn("Stack overflow", serr)
        self.assertEqual(saved, [KC_A >> 8, KC_A & 0xFF], "the main loop must have run the commands")
        self.assertEqual(serr.count("[SIE] EP1 IN 16 bytes"), 4, "two replies, two packets each")
        # uCsim dumps rom as disassembly: one line per byte here, "VI" = 56 49
        self.assertRegex(rom, r"0x%x\s+56\b.*\n0x%x\s+49\b" % (STORE_ADDR, STORE_ADDR + 1),
                         "the flash save must have run")
        self.assertLess(peak, cap, f"stack peak {peak} must stay within {cap} bytes")
        print(f"\n[VIA stack] deepest reached = {peak}/{cap} bytes")


class TestSavedKeymapSurvivesReboot(unittest.TestCase):
    def test_reload_from_flash(self):
        v = Via()
        try:
            v.command(0x05, 0, 0, 0, KC_A >> 8, KC_A & 0xFF)
            # back to the loaded state, as at boot
            v.call("via_init")
            self.assertEqual(v.keycode(0, 0, 0), KC_A)
            # a corrupt record falls back to the compiled keymap
            v.u.cmd("set mem rom 0x%x 0x00" % (STORE_ADDR + 8 + 13))  # (0,0,6) F5's low byte
            v.call("via_init")
            self.assertEqual(v.keycode(0, 0, 0), KC_ESC)
        finally:
            v.close()


class TestKeyboardInterface(unittest.TestCase):
    def setUp(self):
        self.v = Via()

    def tearDown(self):
        self.v.close()

    def send_report(self, keys):
        report = [0x02, 0x00] + (list(keys) + [0] * 6)[:6]
        kr = self.v.sym["keyboard_report"]
        self.v.u.cmd("set mem xram 0x%x %s" % (kr, " ".join("0x%02x" % b for b in report)))
        before = len(self.v.ep_reports(2))
        self.v.call("usb_send_report", dptr=kr)
        return self.v.ep_reports(2)[before:]

    def test_report_protocol_adds_report_id(self):
        self.assertEqual(self.send_report([0x04]), [[REPORT_ID_KEYBOARD, 0x02, 0x00, 0x04, 0, 0, 0, 0, 0]])
        self.assertEqual(self.v.ep_reports(1), [], "nothing on VIA's endpoint")

    def test_boot_protocol_sends_bare_report(self):
        self.v.s.setup(hid_set_protocol(0, iface=1))
        self.assertEqual(self.send_report([0x04]), [[0x02, 0x00, 0x04, 0, 0, 0, 0, 0]])

    def protocol(self):
        self.v.call("usb_device_state_get_protocol")
        return self.v.u.get_sfr(DPL)

    def test_nkro_stays_off_until_host_asks(self):
        # as without VIA: report framing by default, but 6KRO until SET_PROTOCOL(report)
        self.assertEqual(self.protocol(), 0)
        self.v.s.setup(hid_set_protocol(1, iface=1))
        self.assertEqual(self.protocol(), 1)
        self.v.s.setup(hid_set_protocol(0, iface=0))  # VIA's interface: no effect
        self.assertEqual(self.protocol(), 1)

    def test_led_report_with_id(self):
        self.v.s.setup(set_report_output(REPORT_ID_KEYBOARD, 1, 2)).out([REPORT_ID_KEYBOARD, 0x07])
        self.assertEqual(self.v.u.get_xram(self.v.sym["keyboard_state"])[0], 0x07)

    def test_led_report_boot_protocol(self):
        self.v.s.setup(hid_set_protocol(0, iface=1))
        self.v.s.setup(set_report_output(0, 1, 1)).out([0x05])
        self.assertEqual(self.v.u.get_xram(self.v.sym["keyboard_state"])[0], 0x05)


if __name__ == "__main__":
    unittest.main()
