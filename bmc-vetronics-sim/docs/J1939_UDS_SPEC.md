# SAE J1939 & ISO 14229 (UDS) Protokol Referansı

## 1. Uygulanan SAE J1939 PGN Tablosu

| PGN (Dec / Hex) | Kısaltma | Kaynak (SA) | Periyot | Taşınan SPN Sinyalleri |
| :--- | :--- | :--- | :--- | :--- |
| `61444` (`0xF004`) | **EEC1** | `0x00` ECU | 20 ms (50 Hz) | SPN 190 Motor Devri (`0.125 rpm/bit`), SPN 512/513 Tork (`-125% offset`) |
| `61445` (`0xF005`) | **ETC2** | `0x03` TCU | 100 ms (10 Hz) | SPN 524 Seçili Vites, SPN 523 Aktif Vites (`-125 offset`) — Watchdog Heartbeat |
| `65265` (`0xFEF1`) | **CCVS** | `0x00` ECU | 100 ms (10 Hz) | SPN 84 Araç Hızı (`1/256 km/h/bit`), SPN 597 Fren Anahtarı, Limp-Home bayrağı |
| `65262` (`0xFEEE`) | **ET1** | `0x00` ECU | 200 ms (5 Hz) | SPN 110 Soğutma Suyu (`1°C/bit, -40°C`), SPN 175 Yağ Sıcaklığı (`0.03125°C/bit, -273°C`) |
| `65263` (`0xFEEF`) | **EFL/P1** | `0x00` ECU | 200 ms (5 Hz) | SPN 100 Yağ Basıncı (`4 kPa/bit`), SPN 111 Soğutma Suyu Seviyesi (`0.4%/bit`) |
| `65271` (`0xFEF7`) | **VEP1** | `0x27` BMS | 200 ms (5 Hz) | SPN 167 Alternatör & SPN 168 Akü Voltajı (`0.05 V/bit`), SoC (`0.4%/bit`) |
| `65226` (`0xFECA`) | **DM1** | `0x21` BCM | 500 ms (Arızada) | MIL / Amber / Red Stop Lambaları, 19-bit SPN, 5-bit FMI, 7-bit Occurrence Count |

---

## 2. Uygulanan ISO 14229 UDS Komut Örnekleri

| Amaç | İstek (TX HEX) | Beklenen Yanıt (RX HEX) |
| :--- | :--- | :--- |
| Araç VIN Okuma | `22 F1 90` | `62 F1 90 42 4D 43 ...` (`BMC-ALTAY-VET-001`) |
| ECU Yazılım Sürümü | `22 F1 95` | `62 F1 95 ...` (`BMCPWR-ECU-1.0.0`) |
| ISO 26262 Emniyet Durumu | `22 D0 01` | `62 D0 01 00` (`00=NORMAL, 01=LIMP_HOME, 02=EMERGENCY`) |
| Aktif DTC Listesi | `19 02 FF` | `59 02 09 <3-byte DTC + 1-byte status>...` |
| Kilitli İken DTC Silme | `14 FF FF FF` | `7F 14 33` (**SecurityAccessDenied**) |
| Extended Oturuma Geçiş | `10 03` | `50 03 00 32 01 F4` |
| Seed Talebi | `27 01` | `67 01 <HI> <LO>` |
| Key Gönderimi & Kilit Açma | `27 02 <KEY_HI> <KEY_LO>` | `67 02` (Level 1 Unlocked) |
| Kilit Açıkken DTC Silme | `14 FF FF FF` | `54` (Tüm DTC'ler silindi) |
