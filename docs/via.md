# VIA

Optional support for the [VIA](https://www.caniusevia.com) configurator: the VIA app reads and
changes the keymap over USB, and the keyboard keeps it in flash. Code in `src/via`, with the
USB side in `src/smk/usb.c` under `VIA_ENABLE`.

## Turning it on

In the board's `meson.build`:

```meson
'options' : {
    ...
    'via' : '1',
},
```

That defines `VIA_ENABLE` and builds `src/via`. The keymap gets two flash sectors just below
the settings sector (`VIA_STORE_ADDR`, `VIA_STORE_SIZE`); macros get two more just below the
keymap (`VIA_MACRO_STORE_ADDR`, `VIA_MACRO_STORE_SIZE`), and the application's code limit
moves down below both. Keeping the keymap adjacent to settings preserves its address when
macro storage is added. It needs a platform that keeps settings in program flash
(`'settings_store' : 'flash'`). Each layout of the board must also define

```c
#ifdef VIA_ENABLE
const uint8_t keymap_layer_count = sizeof(keymaps) / sizeof(keymaps[0]);
#endif
```

and the board needs a VIA definition (JSON) to load in the app, e.g.
`src/keyboards/leobog-hi75c-pro/via.json`. Boards without the option build exactly as before.

## USB

VIA talks to QMK's raw HID interface: usage page `0xFF60`, usage `0x61`, 32-byte input and
output reports and no report IDs. The SH68F90 has two interrupt IN endpoints, and sinowisp
expects the ISP feature report on interface 1, so a VIA build lays the interfaces out as:

| Interface | Without VIA | With VIA |
| --- | --- | --- |
| 0 | boot keyboard, EP1 IN (16 B) | VIA raw HID, EP1 IN (16 B) |
| 1 | system, consumer, ISP, console, NKRO with report IDs, EP2 IN (64 B) | the keyboard (report ID 3, boot subclass) plus the same reports, EP2 IN (64 B) |

- The host sends a VIA report with SET_REPORT(Output) on EP0, four 8-byte packets; the reply
  goes out on EP1 as two 16-byte packets.
- Interface 1 starts in report protocol, so keyboard reports carry report ID 3. A host that sets
  boot protocol on it (a BIOS) gets plain 8-byte keyboard reports and nothing else on EP2.
- NKRO still only turns on after the host sets report protocol on the keyboard's interface,
  as without VIA.

## Keymap

`VIA_LAYERS` layers (default 4) in XRAM; the compiled keymap fills the first ones and the rest
start transparent. `matrix.c` reads keycodes through `via_keymap_get()` instead of `keymaps[]`.
VIA's keymap buffer is kept as-is (layer, row, column, big-endian), so the buffer commands are
copies.

SMK keycodes are QMK's (VIA protocol 12 numbering), with one translation: SMK numbers the board
and layout keycodes from `SAFE_RANGE` (`QK_USER`), while VIA's *customKeycodes* are `QK_KB_0`
onwards, so `SAFE_RANGE + n` is shown to VIA as `QK_KB_n`. The definition's `customKeycodes`
must therefore list the board's keycodes, then the layout's, in enum order.

The keymap is saved after each key change, after a reset, and once at the end of a whole-buffer
write (VIA writes the buffer in order, so the part that reaches the end is the last). The record
has a header with the layer and matrix sizes and a checksum, written last; anything that does
not match is ignored and the compiled keymap is used.

## Macros

The keymap module also provides VIA protocol 12 macros: 16 slots (`QK_MACRO_0` through
`QK_MACRO_15`) sharing a 1008-byte buffer in XRAM, which is the maximum that fits alongside the
keymap in two flash sectors with an 8-byte record header. The buffer is stored at
`VIA_MACRO_STORE_ADDR`; the keymap store at `VIA_STORE_ADDR` and its contents are unchanged.

Each slot is a NUL-terminated stream in QMK's `send_string` format:

- Printable US-layout ASCII is typed (Shift is sent where the character needs it). `\b`, `\t`,
  `\n`/Enter, Escape and Delete are also mapped; other control characters are skipped.
- `0x01` introduces an action: `0x01 0x01 <keycode>` taps a keycode, `0x02` holds it down and
  `0x03` releases it. Keycodes use SMK/QMK low-byte numbers (modifiers `0xE0`–`0xE7`, basic
  USB HID usages).
- `0x01 0x04 <digits> |` waits for the decimal millisecond count (up to 9999 ms). The `|`
  terminator is optional at the end of the stream.

The last byte of the buffer is VIA's write-in-progress sentinel. VIA sets it to `0xFF` before
writing chunks and clears it to zero when finished; the firmware only saves the whole macro
record when that final byte is zero (or on a reset). A macro does not play while the sentinel is
nonzero. Saving erases both macro sectors, writes the buffer, and writes the header with magic
`VM`, version, count, buffer size and a 16-bit checksum last. At boot a missing, mismatched or
corrupt record leaves all macro slots empty; the keymap record is independent.

Macro keys are resolved in `matrix.c`; a press queues the slot and the main loop runs playback
from `via_macro_task()` via `via_macro_request()`. Releases of the macro key do nothing. Events
emit ordinary keyboard reports, so they follow the selected USB, 2.4 GHz or Bluetooth output.
Between press, release and action events playback waits about 5 ms and pumps `kb_update()` (which
drains the radio queue), the watchdog and sleep-activity tracking, so a long macro does not let
the radio queue underrun or put the keyboard to sleep. Macros are synchronous (like QMK's), so
the keyboard does not scan new keys until the playback finishes. `ID_DYNAMIC_KEYMAP_RESET`
resets only the keymap; `ID_EEPROM_RESET` and the physical factory reset clear both keymap and
macros.

## Supported commands

Protocol version (12), layer count, get/set keycode, get/set keymap buffer, keymap reset,
EEPROM reset, macro count (16), macro buffer size (1008), get/set macro buffer, macro reset,
and the switch matrix state for VIA's key tester. Not supported: encoder mapping, layout
options, bootloader jump.

Custom values (set, get, save) are what a definition's `menus` use, e.g. a lighting page. A
board that has some defines `VIA_CUSTOM_VALUES` in its `kbdef.h` and implements
`via_custom_value_command()` (see `via.h`) in every layout; without it VIA is told they are
unhandled. The Hi75C Pro's default layout answers its Lighting menu on channel 0.

SMK itself only implements `MO(n)` on the base layer, plain keys, modifiers, system/consumer
keys, macro keys and the board's keycodes; other QMK keycodes VIA offers (layer toggles,
mod-tap, ...) do nothing.

## Tests

`tests/test_via.py` runs in the patched uCsim (see `tests/sim.py`) against a VIA build:

    SMK_FIRMWARE=build/leobog-hi75c-pro_default_smk.hex \
        python3 -m unittest discover -s tests -t tests -p test_via.py
