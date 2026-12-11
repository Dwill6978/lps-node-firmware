# A2A self-survey — the pieces that live outside this repo

Anchor-to-anchor self-survey is **three** pieces of code, and only one of them
is the LPS node firmware in this repo. The other two used to exist solely as
local commits in a clone of `bitcraze/crazyflie-firmware`, whose `origin` is
Bitcraze — so they could not be pushed anywhere and would have been lost with
the machine. They are vendored here as a patch plus a script.

| Piece | Where it lives |
|---|---|
| Anchor side — ranges with its neighbours and reports over LPP | `src/uwb_twr_anchor_a2a.c`, this repo |
| Crazyflie data-mule side — forwards anchor distances to the host over CRTP | `crazyflie-firmware-a2a.patch`, here |
| Host receiver — decodes the CRTP stream, prints and optionally logs CSV | `a2a_receive.py`, here |

## Rebuilding the Crazyflie side

The patch is the delta against Bitcraze tag **`2025.02`** (`16c56307`), which is
the commit the original clone was pinned to. Check that tag out rather than
building on `master`, or the patch may not apply and the firmware will not match
what the anchors were tested against.

```bash
git clone https://github.com/bitcraze/crazyflie-firmware
cd crazyflie-firmware
git checkout 2025.02
git submodule update --init --recursive
git apply /path/to/lps-node-firmware-mod/tools/a2a/crazyflie-firmware-a2a.patch
```

It touches four files, +72 lines:

- `src/modules/interface/crtp_localization_service.h` — adds
  `LPS_A2A_DISTANCE_STREAM = 12` to the generic localization packet types.
- `src/modules/src/crtp_localization_service.c` — builds the packet and adds the
  `locSrv.enA2AStream` param that gates it. Streaming is **off** at boot.
- `src/deck/drivers/interface/locodeck.h`, `src/deck/drivers/src/lpsTwrTag.c` —
  surface the anchor-to-anchor distances the deck has collected.

## Wire format

Port `0x06` (`CRTP_PORT_LOCALIZATION`), channel `1`, `data[0] = 12`, then
repeated 4-byte items:

```
srcId  u8
dstId  u8
distance  u16 little-endian, millimetres
```

## Running the receiver

Needs `cflib` only. `locSrv.enA2AStream` is set to `1` by the script on connect,
so nothing streams until you run this.

```bash
./a2a_receive.py radio://0/80/2M/E7E7E7E7E7 --csv survey.csv
```

`--csv` appends and writes a header only for a new or empty file, so repeated
sessions accumulate into one survey log.

> The script creates its cflib cache as `./cache`, relative to the **current
> working directory**, not to the script. Run it from somewhere you don't mind a
> `cache/` directory appearing.
