# rs05_hal — STM32H723 HAL (bare metal) + 4× RobStride EduLite 05

Tahap 1 dari roadmap **HAL → FreeRTOS → Zephyr**.

```
Firmware/
  CUBEMX_SETUP.md      <- MULAI DI SINI: pinout, clock, parameter, integrasi main.c
  App/Inc, App/Src     <- copy ke Core/Inc dan Core/Src project CubeIDE
  tests/               <- simulasi PC: firmware asli + MCP2515 & motor emulasi
python/
  canable/             tes 1 motor via CANable v2 (tanpa STM32): GUI rs05_gui.py + CLI. posisi, speed,
                       MIT/impedansi, zeroing, batas sendi, friksi -> lihat canable/README.md
  _archive/            script CANable lama (tidak dipakai)
  rs05_host.py         library (protocol v2)
  rs05_tests.py        info, health, monitor, setid, zero, home, save, pos, vel-sweep, torque, mit, param
  live_plot.py         plot live torsi / speed / posisi / suhu 4 motor
  plot_log.py          plot CSV
matlab/
  RS05App.m, RS05Link.m, RS05Block.m, build_rs05_model.m, example_script.m
```

Topologi: M1, M2 → CAN1 (MCP2515 #1, SPI1) · M3, M4 → CAN2 (MCP2515 #2, SPI2). CAN ID default 1, 2 per bus.

## Tes tanpa hardware
```bash
cd Firmware/tests
gcc -std=c11 -Istubs -I../App/Inc -I. -o hal_test test_main.c sim.c ../App/Src/*.c -lm
./hal_test
```
Simulasi ini menjalankan **kode firmware yang sama** dengan MCP2515 yang diemulasikan sampai level register dan motor palsu (fisika sederhana + hard stop). Yang dicek: boot, PING, scan ID, POS 4 motor, VEL, MIT, zero, homing, ganti CAN ID, watchdog, bus tanpa motor, dan tidak ada RX overflow.
