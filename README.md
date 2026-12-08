# Mandelbrot cluster

The ESP32-S3 discovers workers by chip-select slot. Connect one worker to CS1 for bring-up, then flash the same worker firmware onto every node. Open the master’s Serial monitor at 9600 baud and type `t` for a 5×3 render that prints the raw escape counts. Connecting and subscribing on the existing BLE page starts the 500×500 render.

Type `s` while the master is idle to query all six slots. Each line shows the slot, GPIO, worker state, and job ID if there is one. During a full render, the master prints a status snapshot about every five seconds while computing, including each worker’s pixel total.

Type a digit from `1` to `6` while idle to run the same 5×3 render on just that slot. This checks whether a specific worker can complete jobs as well as answer PING. A successful single-slot run reports 15 pixels.

## Wiring and SPI timing

| Signal | ESP32-S3 | CH32V003 |
| --- | --- | --- |
| SCK | GPIO17 | PC5 on all workers |
| MOSI | GPIO18 | PC6 on all workers |
| MISO | GPIO8 | PC7 on all workers |
| CS1 through CS6 | GPIO4, 5, 6, 7, 15, 16 | PC1 on the corresponding worker |
| Ground | GND | GND on all workers |

The master sets all six CS outputs high before starting SPI. It uses 100 kHz, mode 3, MSB first, and active-low chip select. `SpiHz`, `ByteGapUs`, `ChipSelectGuardUs`, and `ReplyGuardUs` are at the top of [the master program](src/master/main.cpp).

PC1 is the peripheral’s hardware NSS input with a pull-up. The worker configures PC7 as a floating input outside the reply phase. During a selected reply it switches PC7 to SPI alternate-function push-pull. After the last reply byte, early CS release, or a byte timeout, it restores floating input before resetting SPI. This explicitly disables the PC7 output driver. The WCH manual confirms the default pin mapping and the GPIO input/output modes in §§7.2, 7.2.11.3, and 14. Verify release and turnaround electrically with two workers before attaching the remaining four. [CH32V003 reference manual](https://ch32-riscv-ug.github.io/CH32V003/datasheet_en/CH32V003RM.PDF)

The worker blinks PD4 and PD5 together three times at startup, with 75 ms on and 75 ms off. During jobs it uses active-high PD4 for the PRG LED. `PrgLed` and `PrgLedOn` in [the worker program](src/worker/main.cpp) select the pin and polarity.

## SPI wire format

Each exchange occupies one CS pulse. The master pulls CS low, waits 100 µs, and clocks every request byte on MOSI. It ignores MISO during the request. After the final request byte it waits the normal 100 µs gap plus a 500 µs reply guard, then sends one `00` dummy byte per reply byte. The worker sends the reply on MISO during those clocks. There is a 100 µs gap after every byte, including the last reply byte. The master raises CS and leaves it high for at least 100 µs before the next exchange.

All integers wider than a byte and all IEEE 754 binary32 values are little-endian. Each request and reply ends with its own CRC-8 over all preceding bytes in that direction (polynomial `07`, initial value `00`, no reflection or final XOR). Request lengths include the command and CRC.

| Command | MOSI request in byte order | Request bytes | Reply bytes |
| --- | --- | ---: | ---: |
| `01` PING | Command, CRC | 2 | 7 |
| `02` START_JOB | Command, job ID (u32), first real (f32), imaginary (f32), horizontal step (f32), pixel count (u8), max iterations (u8), CRC | 20 | 7 |
| `03` GET_STATUS | Command, CRC | 2 | 7 |
| `04` READ_RESULT | Command, job ID (u32), expected pixel count (u8), CRC | 7 | 12 + expected count |

A status reply is `A1, state, job ID (u32), CRC`. A result reply is `A1, state, job ID (u32), count (u8), elapsed ms (u32), escape counts (u8 each), CRC`. Job IDs are nonzero, and a worker with no job reports ID zero. A job allows 1–64 pixels and 1–255 iterations. The largest request is 20 bytes and the largest reply is 76 bytes. An unsuccessful READ_RESULT with an in-range expected count returns ERROR, the worker’s current ID, count zero, and zeros in the elapsed and escape-count fields. Unknown commands, invalid CRCs, and out-of-range READ_RESULT counts produce no reply.

| State byte | Meaning |
| --- | --- |
| `00` IDLE | No job accepted yet |
| `01` BUSY | The returned job ID is computing |
| `02` DONE | The returned job ID has a result available |
| `03` ERROR | The request was rejected |

A valid START_JOB turns on the PRG LED and claims the worker’s one result buffer. The worker returns BUSY, then computes with CS high between requests. It checks NSS between Mandelbrot updates, so it can answer a status request while computing. The LED goes off when the final count is stored and the state becomes DONE. Repeating the same START_JOB returns its current state without resetting the computation. An attempt to reuse the ID with different job fields returns ERROR. Starting a different job while BUSY returns BUSY with the active ID. A completed result can be read again until a different job is accepted.

An incomplete request leaves the current job alone. If START_JOB was fully received and validated but its reply was cut short, retrying with the same ID recovers the acknowledgement. SPI resets between exchanges to discard partial bytes. After 50 ms without the next byte, a worker releases MISO and waits for CS to return high before accepting another exchange. Its current computation can continue during that wait.

## Rendering and BLE

The master assigns each free slot the next pending segment of up to 64 pixels, including the 52-pixel segment at the right edge of each full-size row. It polls about every 15 ms, gives each assignment 2 seconds, and allows up to three failed exchanges per assignment. A failed slot goes offline for the rest of that frame and its segment becomes available to another slot under a fresh job ID. The master checks the reply CRC, state, ID, and result length before writing pixels. Serial reports discovery, retries, pixel totals, the longest job per slot, and render time. Worker elapsed time runs from acceptance to completion and includes time spent answering SPI polls.

The full view samples pixel centers from a 3×3 complex-plane square starting at the top left `(-2.25, +1.5)`. Real coordinates increase across a row, imaginary coordinates decrease down the screen, and the step is 0.006 on both axes. The iteration starts at zero, updates `z = z² + c`, then checks `|z|² > 4`. The worker returns the update number at escape, or the iteration cap. The master maps capped counts to black and the remaining counts to RGB565 colors.

The board profile provides a 327,680-byte RAM budget. The master uses a 4,000-byte buffer for four complete RGB565 rows and sends each band before reusing it. The existing page receives 500,000 RGB565 bytes in row-major order, with little-endian pixels and a four-byte little-endian byte offset at the front of each notification. The service and characteristic UUIDs come from [index.html](index.html). A notification carries up to 16 pixel bytes at the default MTU of 23 and 240 at an MTU of 247. Each subscription starts a fresh frame at offset zero, including after reconnecting.

## Build and reference check

```sh
pio run -e master -e worker
c++ -std=c++11 -Wall -Wextra -Werror -Iinclude test/host/reference.cpp -o /tmp/cluster-reference
/tmp/cluster-reference
```

| Environment | PlatformIO RAM | PlatformIO flash |
| --- | ---: | ---: |
| `master` | 48,476 / 327,680 bytes (14.8%) | 912,617 / 3,342,336 bytes (27.3%) |
| `worker` | 624 / 2,048 bytes (30.5%) | 11,464 / 16,384 bytes (70.0%) |

Both builds passed. The RAM figures are build-time figures. They do not measure peak stack or BLE heap usage. The host check passed the known points, the tiny image below, and byte-order and CRC checks. The webpage receiver decoded simulated complete frames at MTUs 23 and 247 and accepted a restart at offset zero after a gap. SPI timing, worker runtime, and over-the-air BLE transfer still require physical testing.

## Bench checklist

1. **One worker.** Flash the master and a single worker on CS1. Type `t` in Serial. Look for `CS1 GPIO4: PING OK` and no valid replies from the empty slots.
2. **Tiny render.** Compare the three rows of counts to the reference below. Check PD4 with a scope or logic analyzer if the PRG LED pulse is too short to see.
3. **Two workers.** Add CS2 and run `t` repeatedly. Use a scope to check CS1, CS2, and MISO. With both CS lines high, weakly pull MISO down and then up in separate runs (for example using 4.7 kΩ) and verify that it follows the pull. During a reply, verify that each worker in turn drives clean high and low levels while the other slot is deselected. Check for intermediate levels or distorted edges and confirm valid replies from both slots.
4. **All six.** Flash the same binary to the remaining workers, then check all six PING replies. Start a full render and check the per-slot pixel totals add to 250,000. Record the longest job times and the total render time before tuning SPI or considering fixed-point arithmetic.
5. **Worker loss.** Open one worker’s CS connection during a full render so its NSS pull-up leaves it deselected. Look for bounded retries, the requeue message, and a complete 250,000-pixel total from all slots combined. With only one worker present, repeat to confirm the `no workers remain` error.
6. **Webpage.** Open the existing page in a browser with Web Bluetooth on HTTPS or localhost. Connect to **Mandelbrot Cluster** and check that the canvas displays a complete frame. Disconnect during a second transfer and reconnect. Check that the new transfer starts at offset zero and completes.

```text
1 3 8 2 1
8 8 8 3 2
1 3 8 2 1
```
