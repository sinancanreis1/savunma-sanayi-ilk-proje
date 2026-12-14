# Gereksinimler ve ISO 26262 Fonksiyonel Güvenlik Matrisi (SRS)

**Sistem:** VetronicsSim-J1939 (Zırhlı Araç Çoklu-ECU CAN/J1939/UDS Simülatörü)

## 1. Fonksiyonel & Emniyet Gereksinimleri İzlenebilirlik Matrisi

| ID | Alan | Gereksinim Tanımı | Emniyet Hedefi / Standart | V&V Testi |
| :--- | :--- | :--- | :--- | :--- |
| **REQ-J1939-01** | Haberleşme | ECU, TCU, BMS ve Gateway mesajları SAE J1939 29-bit kimlik ve SPN ölçekleme/offset kurallarına bit-seviyesinde uygun kodlanıp çözülmelidir. | SAE J1939-71 / J1939-73 | `V&V-001` |
| **REQ-CAN-01** | Bus Arbitrajı | Aynı simülasyon döngüsünde iletilen CAN çerçeveleri en düşük 29-bit CAN ID'sine sahip olan önce teslim edilecek şekilde arbitre edilmelidir. | ISO 11898-1 (CAN 2.0B) | `V&V-002` |
| **REQ-UDS-01** | Diagnostik | UDS sunucusu `0x10`, `0x22`, `0x27`, `0x19`, `0x14`, `0x3E` servislerini sıfır heap tahsisi ile işlemeli; güvenlik kilidi kapalıyken `0x14 ClearDTC` isteğini `NRC 0x33` ile reddetmelidir. | ISO 14229-1 | `V&V-003` |
| **REQ-SAFE-01** | Termal Koruma | Soğutma suyu sıcaklığı `>= 108°C` eşiğine ulaştığında ECU otomatik `LIMP_HOME` moduna geçmeli, hızı `<= 24 km/h` ile sınırlamalı ve `SPN 110 / FMI 0` DTC kaydetmelidir. | ISO 26262 (ASIL-C/D) | `V&V-004` |
| **REQ-SAFE-02** | Watchdog | TCU `ETC2` mesajı `> 350 ms` boyunca CAN hattından alınamazsa Gateway zaman aşımı (`SPN 639 / FMI 9`) üretmeli ve sistem `LIMP_HOME` moduna geçmelidir. | ISO 26262 (ASIL-C) | `V&V-005` |
| **REQ-SAFE-03** | Acil Durdurma | Motor bölmesi yangın alarmı aktif olduğunda sistem `EMERGENCY_STOP` durumuna geçerek motor devrini sıfırlamalı ve `Red Stop Lamp` yakmalıdır. | ISO 26262 (ASIL-D) | `V&V-006` |
| **REQ-PERF-01** | Gerçek Zaman | 50 Hz (20 ms) çoklu-ECU ve CAN arbitraj döngüsü ortalama `< 2.0 ms/tick` altında tamamlanmalıdır. | Deterministik RTOS Bütçesi | `V&V-007` |
