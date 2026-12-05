# CAN_module_Test: uji MCP2515 + TJA1051 dengan satu STM32H723 dan CANable (1 Mbit/s)

Tujuannya mencari letak fault: SPI, chip MCP2515, kristal, transceiver, jalur TX, jalur RX, atau kabel/terminasi.

```
                 SPI1 ── MCP2515 #1 ── transceiver ──┐
 STM32H723  ──── SPI2 ── MCP2515 #2 ── transceiver ──┼── CANH/CANL ── CANable (can_echo.py, PC)
                 FDCANx ─────────────── TJA1051 ─────┘
```

STM mengirim request bergantian di tiap jalur (MCP1, MCP2, TJA). CANable membalas setiap request dengan
echo (ID digeser, semua byte di-invert). CANable juga mengirim **beacon** setiap 50 ms. Isi beacon adalah
jumlah request valid yang sudah diterima CANable dari tiap jalur. Dengan beacon ini STM bisa menguji RX
tanpa bergantung pada TX, dan tahu apakah frame-nya benar-benar sampai di CANable.

```
CAN_module_Test/
  stm32code/Inc/can_test_config.h   <- SEMUA setting & placeholder CubeMX ada di sini
  stm32code/Inc/can_test.h, ct_common.h, ct_mcp2515.h, ct_fdcan.h
  stm32code/Src/can_test.c          logika tes + laporan + vonis
  stm32code/Src/ct_mcp2515.c        driver MCP2515 (self test, one-shot, polled)
  stm32code/Src/ct_fdcan.c          driver FDCAN H7 untuk TJA1051 (self test, one-shot)
  CANABLE/can_echo.py               responder CANable + laporan sisi CANable
```

## 1. CubeMX / CubeIDE

Pakai project baru atau salinan TA_4DOF. **Jangan** campur dengan app Firmware_Gateway di `main.c` yang
sama, karena `app_loop()` juga membaca MCP2515.

1. **SPI1/SPI2 dan pin MCP2515**: sama seperti Firmware_Gateway. Mode 0 (CPOL Low, CPHA 1 Edge),
   8 bit, NSS software. Label pin `CAN1_CS` (PA4) dan `CAN2_CS` (PD8) sebagai GPIO_Output, awalnya
   High. Pin INT tidak dipakai.
2. **FDCAN untuk TJA1051**: aktifkan FDCAN1 (atau 2/3), Mode Normal / Classic. Pin TX/RX, misalnya
   PD1 = TX dan PD0 = RX (jangan PA11/PA12, karena itu USB). Pilih **kernel clock FDCAN yang kelipatan
   1 MHz**, misalnya PLL1Q = 80 MHz atau HSE 25 MHz. Bit timing di CubeMX tidak perlu diisi dengan
   benar, karena kode menghitung ulang untuk 1 Mbit/s.
3. Kalau pin **S** TJA1051 disambung ke GPIO: jadikan GPIO_Output, isi `CT_TJA_S_PORT/PIN`. Kode akan
   menariknya LOW. Kalau tidak disambung ke GPIO, **S harus diikat ke GND**. S HIGH = silent, artinya
   TJA bisa menerima tapi tidak pernah mengirim.
4. **Output laporan**: USB CDC (USB_DEVICE, CDC, sama seperti TA_4DOF) atau UART
   (`CT_OUTPUT_USB_CDC 0` + `CT_UART`).
5. Salin `stm32code/Inc/*` ke `Core/Inc` dan `stm32code/Src/*` ke `Core/Src`.
6. Buka `can_test_config.h` dan isi baris bertanda `>>> CUBEMX <<<`: `hfdcan1`, pin RX FDCAN,
   pin S, dan `CT_MCP_OSC_HZ` (kristal modul: 8/16/20 MHz).
7. `main.c`:
   ```c
   /* USER CODE BEGIN Includes */
   #include "can_test.h"
   /* USER CODE BEGIN 2 */
   can_test_init();
   /* USER CODE BEGIN 3 (di dalam while(1)) */
   can_test_loop();
   ```
   Kalau pakai salinan TA_4DOF: hapus/komentari `app_init()` / `app_loop()`.
   `usbd_cdc_if.c` di TA_4DOF memanggil `usb_link_rx_isr()`. Biarkan `usb_link.c` tetap ada di
   project, atau hapus baris itu.

## 2. Wiring bus

- CANH dan CANL dari ketiga transceiver ke CANable. Pasang **terminasi 120 Ω di kedua ujung**
  (jumper CANable + satu resistor di ujung lain). Saat semua mati, ukur antara H dan L: harus **≈ 60 Ω**.
- GND STM dan GND CANable harus tersambung.
- TJA1051: VCC **5 V**. VIO (varian /3) = 3.3 V. TXD dari pin FDCAN_TX, RXD ke pin FDCAN_RX.
- Untuk mengisolasi fault paling jelas, **uji satu jalur sekaligus**: sambungkan hanya transceiver itu
  ke CANable, lalu matikan jalur lain di config (`CT_ENABLE_xxx 0`). Kalau semua jalur di satu bus,
  node STM yang lain ikut memberi ACK. Tes tetap jalan, dan kolom `canSaw` dari beacon tetap
  memisahkan per jalur, tetapi vonis "TX gagal" bisa tertutup ACK dari node lain.

## 3. Menjalankan

```powershell
cd rs05_hal
.venv\Scripts\Activate.ps1
cd CAN_module_Test\CANABLE
python can_echo.py -p COM9                          # CANable slcan
python can_echo.py -p COM9 --stm-port COM8          # sekaligus tampilkan laporan STM (USB CDC STM = COM8)
python can_echo.py -p COM9 --stm-port COM8 --log hasil.txt
python can_echo.py --iface gs_usb -p 0              # CANable candleLight (bisa lihat error frame)
```
Jalankan `can_echo.py` lebih dulu, atau kapan saja. CANable slcan baru ikut memberi ACK setelah channel
dibuka oleh skrip. Laporan STM juga bisa dibuka dengan terminal serial biasa. Isinya sama dengan
`g_ct`, `g_ct_mcp[0..1]`, dan `g_ct_fd` di Live Expressions.

## 4. Membaca hasil

Laporan STM (sisi CANable → STM, plus hasil kirim STM), per jendela 1 s:

```
path  txReq   ACK  NACK  tout | echoOK lost late  bad | beacon canSaw canBad | TEC REC | lat us
MCP1    310   310     0     0 |    310    0    0    0 |     20    310      0 |   0   0 | 900/1800/6000
>> MCP1: OK
```

| Kolom | Arti |
|---|---|
| ACK / NACK / tout | frame STM di-ACK / gagal di bus (one-shot) / controller tidak selesai kirim |
| echoOK / lost / late / bad | echo benar / tidak datang dalam 50 ms / datang terlambat / isi salah |
| beacon | beacon CANable yang diterima. Ini **tes RX murni** |
| canSaw / canBad | request valid / rusak yang dilihat CANable (dari beacon) |
| TJA LEC | jenis error FDCAN: ACK, bit0, bit1, stuff, form, crc |
| MCP EFLG/TXERR/MERR/RXOVF | flag error MCP2515, error saat kirim, error pesan, RX overflow |

Laporan `can_echo.py` (sisi STM → CANable): `valid/bad`, `missing` (dari celah seq), `echoErr`, dan
`cases 0..7`, yaitu pola mana saja yang sudah lewat.

### Tabel vonis → letak fault

| Vonis | Kemungkinan penyebab |
|---|---|
| `GAGAL INIT: MCP2515 tidak menjawab (0xFF)` | VCC/GND modul, CS salah, SO (MISO) putus, SCK |
| `GAGAL INIT: MISO selalu 0` | SO short ke GND / pin salah / chip mati |
| `GAGAL INIT: register reset salah` | mode SPI salah (harus mode 0), data size bukan 8 bit |
| `GAGAL INIT: tulis SPI korup` | MOSI/SCK, modul 5 V dengan sinyal 3.3 V, SPI terlalu cepat |
| `GAGAL INIT: loopback internal gagal -> kristal` | kristal/osilator MCP2515 tidak jalan (solder) |
| `GAGAL INIT: clock FDCAN ...` / `FDCAN_HAL_ERROR` | kernel clock FDCAN di CubeMX / handle / RAM offset |
| `TIDAK ADA KOMUNIKASI` | transceiver tanpa VCC, CANH/CANL putus/tertukar, tanpa terminasi, bitrate beda, `can_echo.py` belum jalan |
| `TX GAGAL, RX OK` | STM bisa menerima tapi tidak bisa mengirim: TXD/TXCAN → transceiver putus, **pin S TJA1051 HIGH**, transceiver rusak di sisi TX |
| ... `[BIT0 error ...]` (TJA) | FDCAN mengirim dominan tapi membaca resesif: TXD putus, S HIGH, TJA tanpa 5 V |
| `TX MACET` / `BIT1 error` / `RX pin LOW saat idle` | bus tertahan dominan: CANH–CANL short, RXD stuck low, TJA tanpa VCC |
| `RX GAGAL, TX OK` | frame keluar dan di-ACK, tapi STM tidak menerima apa pun: RXD/RXCAN dari transceiver putus, transceiver rusak di sisi RX |
| `ACK dari node lain, CANable TIDAK melihat` | bus bersama: node lain yang ACK. Sambungan jalur ini ke CANable bermasalah |
| `INTERMITTEN x%` | terminasi (cek 60 Ω), kabel/GND, bit timing. **MCP2515 8 MHz @ 1 Mbit/s di luar spec**: kalau hanya jalur MCP yang intermiten, solusinya kristal 16 MHz + `CT_MCP_OSC_HZ 16000000u` |
| `can_echo.py`: `PAYLOAD RUSAK` | data rusak dari STM ke CANable (sangat jarang karena dilindungi CRC CAN, berarti ada bug/konfigurasi) |
| `can_echo.py`: beacon gagal | tidak ada node yang ACK frame CANable: semua jalur RX STM mati / STM belum jalan |

Pola yang diuji per jalur: `0x55`, `0xAA`, `0x00` dan `0xFF` (bit stuffing berat), DLC 0, DLC 1..8
counter, ID 29-bit + PRNG dengan nomor urut, dan ID 29-bit walking-bit.

## 5. Catatan

- Kode ini sudah dicek sintaksnya terhadap HAL STM32H7 V1.13.0, tetapi **belum dijalankan di board**.
- Protokolnya (ID, payload, beacon) harus sama di `can_test.h` / `can_test.c` dan `can_echo.py`.
- Latensi echo lewat slcan di Windows biasanya 1–10 ms. Kalau sering `late`, naikkan
  `CT_RESP_TIMEOUT_MS`.
- slcan tidak melaporkan error frame atau gagal ACK ke Python. `gs_usb` (candleLight) lebih informatif.
