# Benchmark for ver.3.0.0

Commit ID: d8835fb30a7c46b9eb07e13ef20559edddfc4a32

## Environment

USB Hub Usage: No

```powershell
(.venv) PS C:\Users\kiyomaro> function prompt { "> " }
> (Get-CimInstance Win32_Processor).Name
13th Gen Intel(R) Core(TM) i7-13620H
> (Get-CimInstance Win32_ComputerSystem).TotalPhysicalMemory / 1GB
15.6787643432617
> (Get-CimInstance Win32_OperatingSystem).Caption
Microsoft Windows 11 Home
> (Get-CimInstance Win32_OperatingSystem).Version
10.0.26300
> $PSVersionTable.PSVersion.ToString()
7.6.11
> python --version
Python 3.13.14
> pip freeze
pyserial==3.5
> 
```

## CDC Speed Test

```powershell
> python ./test/cdc_speed_test.py COM8 --rx --chunk-size 16 --iteration 2 --duration 10
usb port name: COM8

serial number: N3C02
slcan version: VW1K8
detail:
    v: hardware="USB2CANFDV1", software="3.0.0", url="github.com/Nakakiyo092/usb2canfdv1"

can port status: closed

ping: [310, 242, 319, 200, 207] us

tx speed:    191.31 kB/s          1530.47 kbits/s
rx speed:    573.93 kB/s          4591.41 kbits/s
message loss:  0  /  956544

device status: 
detail:
    z: time_ms=0x13FD, time_us=0x24115DE7, cycle_time_us_ave_max=[0x014, 0x0E1], theoretical_bus_load_percent=00

tx speed:    191.98 kB/s          1535.85 kbits/s
rx speed:    575.94 kB/s          4607.54 kbits/s
message loss:  0  /  959904

device status: 
detail:
    z: time_ms=0x3CA3, time_us=0x24B022FB, cycle_time_us_ave_max=[0x014, 0x0DB], theoretical_bus_load_percent=00

> python ./test/cdc_speed_test.py COM8 --tx --chunk-size 16 --iteration 2 --duration 10
usb port name: COM8

serial number: N3C02
slcan version: VW1K8
detail:
    v: hardware="USB2CANFDV1", software="3.0.0", url="github.com/Nakakiyo092/usb2canfdv1"

can port status: closed

ping: [285, 194, 165, 173, 170] us

tx speed:    543.77 kB/s          4350.14 kbits/s
rx speed:      3.91 kB/s            31.30 kbits/s
message loss:  0  /  39120

device status: 
detail:
    z: time_ms=0x9D4B, time_us=0x2629B3CD, cycle_time_us_ave_max=[0x014, 0x0D5], theoretical_bus_load_percent=00

tx speed:    550.66 kB/s          4405.30 kbits/s
rx speed:      3.96 kB/s            31.69 kbits/s
message loss:  0  /  39616

device status: 
detail:
    z: time_ms=0xC5EF, time_us=0x26C87509, cycle_time_us_ave_max=[0x014, 0x0D3], theoretical_bus_load_percent=00

> 
```

## CAN Communication Test

```powershell
> python ./test/communication_test.py                                                  
.
================================================================
test_full_grid_report  (S = nominal index, Y = data index)
Legend: .=pass  E=bus_error  P=passive  O=bus-off  -=skip  ?=other

      Y0  Y1  Y2  Y3  Y4  Y5  Y6  Y7  Y8  Y9 
 S0   .   .   P   -   P   P   -   -   -   - 
 S1   .   .   .   -   P   P   -   -   -   - 
 S2   .   .   .   -   .   .   -   -   -   - 
 S3   .   .   .   -   .   .   -   -   -   - 
 S4   .   .   .   -   .   .   -   -   -   - 
 S5   .   .   .   -   .   .   -   -   -   - 
 S6   .   .   .   -   .   .   -   -   -   - 
 S7   .   .   .   -   .   .   -   -   -   - 
 S8   .   .   .   -   .   .   -   -   -   - 
 S9   -   -   -   -   -   -   -   -   -   - 

summary:  pass=40  busErr=0  passive=5  busOff=0  skip=55  other=0
================================================================
.
================================================================
test_sp_grid_report  (nominal S8, rows = data SP, columns = data bit rate)
CAN clock: DUT 40 MHz, AUX 40 MHz
Legend: .=pass  E=bus_error  P=passive  O=bus-off  -=not representable  ?=other

         1M   2M   4M   5M   8M  10M  16M  20M
  20%    .    .    .    -    -    -    -    - 
  25%    .    .    -    .    -    -    -    - 
  30%    .    .    .    -    -    -    -    - 
  35%    .    .    -    -    -    -    -    - 
  40%    .    .    .    -    .    -    -    - 
  45%    .    .    -    -    -    -    -    - 
  50%    .    .    .    .    -    .    -    - 
  55%    .    .    -    -    -    -    -    - 
  60%    .    .    .    -    .    -    -    - 
  65%    .    .    -    -    -    -    -    - 
  70%    .    .    .    -    -    -    -    - 
  75%    .    .    -    .    -    .    -    - 
  80%    .    .    .    -    .    -    -    - 
  85%    .    .    -    -    -    -    -    - 
  90%    .    .    .    -    -    -    -    - 
  95%    .    .    -    -    -    -    -    - 

summary:  pass=48  busErr=0  passive=0  busOff=0  skip=80  other=0
================================================================
.
----------------------------------------------------------------------
Ran 3 tests in 308.845s

OK
> 
```

## CAN Stress Test

```powershell
> python ./test/can_stress_test.py --rate 2000

=========================================================
 stress_test target devices
=========================================================
 DUT (COM9):
   slcan version: VW1K8-DEBUG
   serial number: N3C01
 AUX (COM8):
   slcan version: VW1K8
   serial number: N3C02
=========================================================
Starting: frame_type=b, S8/Y5, payload=64 bytes, rate=2000.0 fps, duration=60 s, ping_id=0x100, echo_id=0x101
Press Ctrl-C to stop early.

  t+    10s  sent=   20046  recv=   20041  pending=    5  corrupt=  0  ~ 2000.3 fps
  t+    20s  sent=   40096  recv=   40091  pending=    5  corrupt=  0  ~ 2000.1 fps
  t+    30s  sent=   60038  recv=   60032  pending=    6  corrupt=  0  ~ 1999.9 fps
  t+    40s  sent=   80085  recv=   80080  pending=    5  corrupt=  0  ~ 1999.9 fps
  t+    50s  sent=  100028  recv=  100023  pending=    5  corrupt=  0  ~ 1999.9 fps

======================================================================
 stress_test summary  (elapsed 60.0 s, target 2000.0 fps)
======================================================================
  Pings sent (DUT->AUX):           120069
  Pings observed at AUX:           120069
  Echos sent (AUX->DUT):           120069
  Echos observed at DUT:           120069
  Echos with corrupted payload:    0
  Unexpected frames at DUT:        0
  Unexpected frames at AUX:        0
  Rejected commands ([BELL]):      DUT=0  AUX=0
  End-to-end loss:                 0 (0.00 %)
  Actual achieved rate:            1999.9 fps

  DUT final F: F00
  AUX final F: F00
======================================================================
> python ./test/can_stress_test.py --rate 4000

=========================================================
 stress_test target devices
=========================================================
 DUT (COM9):
   slcan version: VW1K8-DEBUG
   serial number: N3C01
 AUX (COM8):
   slcan version: VW1K8
   serial number: N3C02
=========================================================
Starting: frame_type=b, S8/Y5, payload=64 bytes, rate=4000.0 fps, duration=60 s, ping_id=0x100, echo_id=0x101
Press Ctrl-C to stop early.

  t+    10s  sent=   27244  recv=   27225  pending=   19  corrupt=  0  ~ 2719.4 fps
  t+    20s  sent=   54516  recv=   54499  pending=   17  corrupt=  0  ~ 2720.5 fps
  t+    30s  sent=   81652  recv=   81634  pending=   18  corrupt=  0  ~ 2721.3 fps
  t+    40s  sent=  108892  recv=  108872  pending=   20  corrupt=  0  ~ 2720.9 fps
  t+    50s  sent=  136140  recv=  136113  pending=   27  corrupt=  0  ~ 2720.6 fps

======================================================================
 stress_test summary  (elapsed 60.0 s, target 4000.0 fps)
======================================================================
  Pings sent (DUT->AUX):           163236
  Pings observed at AUX:           163236
  Echos sent (AUX->DUT):           163236
  Echos observed at DUT:           163236
  Echos with corrupted payload:    0
  Unexpected frames at DUT:        0
  Unexpected frames at AUX:        0
  Rejected commands ([BELL]):      DUT=0  AUX=0
  End-to-end loss:                 0 (0.00 %)
  Actual achieved rate:            2720.0 fps

  DUT final F: F00
  AUX final F: F00
======================================================================
> 
```

## Long Time Test

```powershell
> python ./test/long_time_test.py COM8 --duration 3 --with-receiver
usb port name: COM8

serial number: N3C02
slcan version: VW1K8
detail:
    v: hardware="USB2CANFDV1", software="3.0.0", url="github.com/Nakakiyo092/usb2canfdv1"

can port status: open/normal (1M/5Mbps)

ping: [227, 192, 231, 264, 175, 168, 242, 249, 237, 245] us


--- Stats at 0.017 hours ---

sent frames: 1528 / 1528 (-0)
  resync-detected drops: 0

status check: 1528 samples
  no error: 1528
  buffer error: 0
  can bus error: 0

timestamp comparison (host - device): 1527 samples
  ave abs error: 22.5 us
  max abs error: 172 us
  failures: 0
    of which >32767 us: 0
    of which sentinel: 0

clock accuracy: 59 sec
  clock offset: 0.0 ms
  drift upper bound: 45.3 ppm
  drift lower bound: 0.0 ppm
  (reference, time.time() based):
    host perf_counter vs wall clock: -0.1 ppm
    device drift vs wall clock:      +0.7 ppm


... snip ...


--- Stats at 3.033 hours ---

sent frames: 268059 / 268059 (-0)
  resync-detected drops: 0

status check: 268059 samples
  no error: 268059
  buffer error: 0
  can bus error: 0

timestamp comparison (host - device): 268058 samples
  ave abs error: 23.8 us
  max abs error: 2777 us
  failures: 0
    of which >32767 us: 0
    of which sentinel: 0

clock accuracy: 10920 sec
  clock offset: 6.8 ms
  drift upper bound: 0.9 ppm
  drift lower bound: 0.4 ppm
  (reference, time.time() based):
    host perf_counter vs wall clock: +13.4 ppm
    device drift vs wall clock:      -12.8 ppm

> 
```
