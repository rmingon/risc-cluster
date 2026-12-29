# RISC-V Cluster

**25 RISC-V microcontrollers on one board, ~1.3 GHz combined, for about 10 bucks of silicon.**

One CH32V307 master on Ethernet drives 24 tiny CH32V0xx workers over a shared I2C bus.
Send it work from your network, it splits it between the workers and gives you the result.

[Hackaday](https://hackaday.io/project/204036-13ghz-for-only-10-bucks) · [Tindie](https://www.tindie.com/products/rmingon/risc-v-cluster-13ghz-combined/)

![the cluster running](./gif.gif)

---

## Distributed Mandelbrot

The demo that ships with the firmware. Open `http://<master ip>/` and the master
starts handing out rows of the Mandelbrot set to every worker it found on the bus.
Each worker computes its row in fixed point, the master collects them and the page
redraws as they come in. Click to zoom, shift+click to zoom out.

![rendered by the workers](./docs/gallery.png)

<sub>Full set, seahorse valley and a ×26 000 zoom near −0.7436 + 0.1318i. Rendered with the worker code (`mandelbrot/slave/User/mandel.c`), same Q4.28 math and palette as on the board.</sub>

![web page served by the master](./docs/web.png)

<sub>The page served by the master. The thin strip on the right shows which worker computed each row; "show nodes" paints the whole image that way.</sub>

How it works:

- **Workers** have no FPU, so everything is **Q4.28 fixed point** on
  `int32`, squares in 64 bit. Enough precision to zoom about a million times.
- Points inside the **main cardioid and the period 2 bulb** are detected with a
  closed form test and never iterated. Those are the points that run to max
  iterations, so the full view needs 3 to 6 times fewer iterations, same pixels.
- A row is 224 pixels packed **4 bits per pixel** (112 bytes), so the slow I2C bus
  carries half the data. `0` is inside the set, `1..15` is how fast the point escaped.
- The **master** keeps one row in flight per worker and polls them every 2 ms. A worker
  that stops answering gets its row taken back and given to another one, after 5
  failures in a row it is left out until the next render.
- Each worker times itself with SysTick, so the page shows **cpu time, rows and
  Miter/s per chip**, and you can see the load balancing live.

| Endpoint | Returns |
| -------- | ------- |
| `GET /` | the page |
| `GET /start?x=&y=&d=&it=` | start a render, top-left corner and pixel step in Q4.28, max iterations |
| `GET /status` | JSON: progress, row owners, per-worker stats |
| `GET /img` | raw image, 168 rows × 112 bytes |

The page lives in `mandelbrot/web/index.html`, `tools/html2c.py` turns it into `mandelbrot/master/User/page.h`.

---

## Hardware

![3D](./3d.png)

| | Master | Workers |
| - | ------ | ------- |
| MCU | CH32V307RCT6 | CH32V006 (on the CH32V003F4P6 footprint) |
| Count | 1 | 24 |
| Core | RISC-V QingKe V4F, 144 MHz | RISC-V QingKe V2C, 48 MHz |
| Memory | 256K flash / 64K RAM | 62K flash / 8K RAM |
| Role | Ethernet (10M PHY), I2C master, scheduler | I2C slave, compute |

Plus a CH340C USB-UART for the master console, AMS1117 3.3V regulator, RJ45 with
magnetics, a LED per chip and programming headers. 4 layer board, KiCad files in
`hardware/`.

```
                    Ethernet (UDP :1000, HTTP :80)
                               │
                     ┌─────────┴─────────┐
                     │  CH32V307 master  │
                     └─────────┬─────────┘
                       I2C2 (PB10/PB11)
   ┌──────────┬──────────┬─────┴────┬──────────┬───────────┐
 ┌─┴──┐     ┌─┴──┐     ┌─┴──┐     ┌─┴──┐     ┌─┴──┐       ┌─┴──┐
 │0x10│     │0x11│     │0x12│     │0x13│     │0x14│  ...  │0x27│
 └────┘     └────┘     └────┘     └────┘     └────┘       └────┘
```

![pcb](./pcb.png)
![schematic](./schematic.png)

---

## Talking to the cluster

`tools/cluster.py` speaks the master UDP protocol, no dependencies.

```console
$ ./tools/cluster.py --host 192.168.1.194 scan
$ ./tools/cluster.py cmd all 0x52 2        # every worker blinks twice
$ ./tools/cluster.py info 0x10
$ ./tools/cluster.py read 0x11 0x80 16     # first 32 pixels of the last row 0x11 computed
$ ./tools/cluster.py flash 0x11 slave.bin  # update one worker over the network
```

`CLUSTER_HOST` can replace `--host`.

### UDP protocol

Port 1000, one request per datagram, big endian. Full description in `mandelbrot/master/User/proto.h`.

```
request: seq op addr data..
reply:   seq op status data..
```

| Op | Name | Data | Reply |
| -- | ---- | ---- | ----- |
| `01` | PING | | version, worker count |
| `02` | SCAN | | addresses found |
| `10` | WRITE | reg, bytes | |
| `11` | READ | reg, len | bytes |
| `12` | CMD | cmd, timeout, params | status, error, args. addr 0 = every worker |
| `20` `21` `22` | BOOT / CHUNK / FINISH | firmware update | |

### Worker registers

Each worker is a 256 byte register file on I2C. Write the params at `0x10`, then the
command at `0x00`, the worker sets `0x00` back to 0 when it's done.
Everything is in `mandelbrot/slave/User/i2c_regs.h`.

| Reg | | | Cmd | |
| --- | - | - | --- | - |
| `0x00` | command | | `0x01` | reset |
| `0x01` | status (`AA` app, `BB` boot) | | `0x03` | jump to bootloader |
| `0x02` | version | | `0x40` | info |
| `0x05` | heartbeat | | `0x41` | set address |
| `0x0B` | last error | | `0x50` `0x51` `0x52` | led, gpio, blink |
| `0x10` | params | | `0x60` | compute a Mandelbrot row |
| `0x20` | results | | `0x30`-`0x33` | bootloader |
| `0x80` | big buffer (row data) | | | |

---

## Firmware

| Folder | What |
| ------ | ---- |
| `mandelbrot/master/` | CH32V307: DHCP, UDP protocol (`proto.c`), I2C bus (`i2c_bus.c`), Mandelbrot scheduler (`mandel.c`), web server (`http.c`) |
| `mandelbrot/slave/` | worker app, linked at `0x2000` |
| `mandelbrot/slave_bootloader/` | I2C bootloader, first 8K of the worker flash |
| `tools/` | `cluster.py`, `html2c.py` |
| `mandelbrot/web/` | source of the page served by the master |

Built with MounRiver Studio 2 and flashed with a WCH-LinkE. Each of `mandelbrot/master`,
`mandelbrot/slave` and `mandelbrot/slave_bootloader` opens as its own project, WCH Debug
files and `libwchnet.a` included.

Worker flash layout:

| Address | Content |
| ------- | ------- |
| `0x0000 - 0x1FFF` | I2C bootloader (8K) |
| `0x2000 - 0xF7FF` | application (54K) |

The worker I2C address comes from option byte Data0, so every worker runs the same
binary. Blank Data0 means `0x10`.

First install, with the WCH-LinkE, on each worker:

1. flash `slave_bootloader` (full erase)
2. flash `slave` (its `.template` has Erase All off so the bootloader stays)
3. give it its address: `./tools/cluster.py setaddr 0x10 0x11`, one worker powered
   at a time, or set Data0 in WCH-LinkUtility

After that a worker can be updated over the network:

```console
$ riscv-none-embed-objcopy -O binary obj/slave.elf slave.bin
$ ./tools/cluster.py flash 0x11 slave.bin
```

The master reboots the worker into its bootloader, sends the image in 64 byte chunks
and checks a CRC32 at the end. The first page is written last, so an interrupted
update leaves the worker in its bootloader, ready for another try.

The master RAM is tight (the Mandelbrot image takes 18K of the 64K), keep that in
mind before growing network buffers in `net_config.h`.

---

## Bill of materials

| Component | Qty | Description |
| --------- | --- | ----------- |
| CH32V307RCT6 | 1 | master MCU (LQFP-64) |
| CH32V006 | 24 | worker MCUs |
| AMS1117-3.3 | 1 | 3.3V regulator |
| CH340C | 1 | USB-UART |
| LEDs | 25 | status |
| Resistors | 29 | 0603 |
| Capacitors | 52 | 0603 |
| Connectors | 5 | USB, Ethernet, programming headers |

## License

Hardware under CERN Open Hardware Licence v2, Strongly Reciprocal ([CERN-OHL-S v2](LICENSE-HARDWARE)).

The firmware uses WCH (Nanjing Qinheng Microelectronics) peripheral and network
libraries, which come with their own terms.
