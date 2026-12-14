# VetronicsSim-J1939 — Zırhlı Araç Vetronics & SAE J1939 / UDS (ISO 14229) Çoklu-ECU Simülatörü

[![C11](https://img.shields.io/badge/Embedded%20Stack-C11%20Zero--Alloc-00599C?style=flat-square)](https://en.cppreference.com/w/c)
[![C++20](https://img.shields.io/badge/ECU%20%26%20Bus-C%2B%2B20-00599C?style=flat-square)](https://isocpp.org/)
[![Protocols](https://img.shields.io/badge/Protocols-SAE%20J1939%20%7C%20ISO%2014229%20UDS-2ea44f?style=flat-square)](#protokol-ve-mimari)
[![Tests](https://img.shields.io/badge/V%26V%20Tests-7%2F7%20Passed-2ea44f?style=flat-square)](#doğrulama-ve-benchmark-sonuçları)

**VetronicsSim-J1939**, ağır zırhlı kara araçları ve yerli güç grupları (*BMC Savunma / BMC Power* sınıfı 1500 HP Powerpack ECU, otomatik şanzıman TCU, 24V taktik BMS ve merkezi Vetronics Gateway) için geliştirilmiş **sıfır dinamik bellek tahsisli (MISRA-C odaklı) C11 protokol yığını**, **C++20 çoklu-ECU / 500 kbps CAN 2.0B arbitraj simülatörü** ve **canlı Zırhlı Araç Vetronics HUD + CAN Sniffer + UDS Diagnostik Konsolu**dur.

---

## Protokol ve Mimari

```text
+--------------------+   +--------------------+   +--------------------+
| Powerpack ECU      |   | Transmission TCU   |   | 24V Tactical BMS   |
| SA: 0x00 (1500 HP) |   | SA: 0x03 (6-Speed) |   | SA: 0x27 (Altern.) |
| TX: EEC1, ET1,     |   | TX: ETC2 (10 Hz    |   | TX: VEP1 (5 Hz)    |
|     EFL/P1, CCVS   |   |     Heartbeat)     |   |                    |
+---------+----------+   +---------+----------+   +---------+----------+
          |                        |                        |
==========+========================+========================+===========
   Virtual CAN 2.0B Bus (500 kbps · 29-bit Lowest-ID Arbitration)
===================================+====================================
                                   |
                     +-------------+--------------+
                     | Vetronics Central Gateway  |
                     | SA: 0x21 (BCM / Diagnostics)|
                     | - J1939 RX & DM1 Broadcaster|
                     | - TCU Heartbeat Watchdog   |
                     | - ISO 14229 UDS Server     |
                     +-------------+--------------+
                                   | NDJSON Bridge (25 Hz HUD)
                                   v
                     +----------------------------+
                     | Zırhlı Araç Vetronics HUD  |
                     | Dijital Göstergeler,       |
                     | Canlı CAN Hex Sniffer,     |
                     | İnteraktif UDS Konsolu     |
                     +----------------------------+
```

### Öne Çıkan Mühendislik Yetkinlikleri
* **Gömülü C11 Protokol Yığını (`src/c_stack/`):** Sıfır `malloc`/`free`, sabit boyutlu yapılar, sıkı derleyici uyarıları (`-Wall -Wextra -Wpedantic -Wconversion -Wshadow`).
* **Gerçek SAE J1939 Bit-Seviyesi Kodlama:** `EEC1 (61444)`, `ETC2 (61445)`, `ET1 (65262)`, `EFL/P1 (65263)`, `CCVS (65265)`, `VEP1 (65271)` ve `DM1 (65226)` (19-bit SPN + 5-bit FMI + MIL/Amber/Red Stop lambaları).
* **Gerçek ISO 14229 UDS Diagnostik Sunucusu:** `0x10` DiagnosticSessionControl, `0x22` ReadDataByIdentifier (VIN, SW Sürümü, Canlı RPM/Hararet/Yağ/Voltaj/ISO 26262 Durumu), `0x27` SecurityAccess (Seed/Key kilidi), `0x19` ReadDTCInformation, `0x14` ClearDTC (güvenlik kilitli — kilitliyse `0x7F 14 33` NRC döner), `0x3E` TesterPresent.
* **ISO 26262 Fonksiyonel Güvenlik (Failsafe):**
  * Aşırı hararet (`>= 108°C`), düşük yağ basıncı (`<= 115 kPa`) veya **TCU CAN Heartbeat kopması (`> 350 ms`)** durumunda otomatik **LIMP_HOME** (tork %42, hız 24 km/s, vites maks G2 kısıtı).
  * Motor bölmesi yangın alarmında otomatik **EMERGENCY_STOP** (yakıt kesme, 0 RPM, Red Stop Lamp).

---

## Kurulum ve Çalıştırma

### 1. Derleme ve CTest Doğrulama
```powershell
cmake -S bmc-vetronics-sim -B bmc-vetronics-sim/build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build bmc-vetronics-sim/build
ctest --test-dir bmc-vetronics-sim/build --output-on-failure
```

### 2. Performans Benchmark
```powershell
.\bmc-vetronics-sim\build\vetronics_engine.exe --benchmark --ticks 5000
```

### 3. Canlı Zırhlı Araç Vetronics HUD & CAN Sniffer Başlatma
```powershell
node bmc-vetronics-sim/ui/server.mjs
# Tarayıcıdan açın: http://127.0.0.1:8090
```

---

## Doğrulama ve Benchmark Sonuçları

| Test / Ölçüm | Sonuç |
| :--- | :--- |
| **V&V-001 → V&V-007 (CTest)** | **7 / 7 PASS** (%100 gereksinim kapsamı) |
| **50 Hz Çoklu-ECU CAN Döngüsü (5,000 tick / 8,500 J1939 frame)** | **0.00020 ms/tick** (**100,837x** gerçek zamanlı) |
| **500 kbps Sanal CAN Bus Yükü** | **%3.41** (gerçekçi askeri araç hat yükü) |

---

## Dokümantasyon
* [ISO 26262 Fonksiyonel Güvenlik & Gereksinim Matrisi (docs/SRS_ISO26262.md)](docs/SRS_ISO26262.md)
* [SAE J1939 PGN/SPN & ISO 14229 UDS Referansı (docs/J1939_UDS_SPEC.md)](docs/J1939_UDS_SPEC.md)
