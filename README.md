# Savunma Sanayii Mühendislik Portföyü — VetronicsSim-J1939 & SwarmSim-EW

Bu depo, savunma sanayii standartlarında (**C11 / Modern C++20**, **SAE J1939**, **ISO 14229 UDS**, **ISO 26262 Failsafe**, **EKF GNC**, **CTest V&V** ve **SRS/SDD dokümantasyonu**) geliştirilmiş iki uçtan uca savunma simülasyon uygulamasını içerir:

| Proje | Dizin | Hedef Alan | Temel Teknolojiler |
| :--- | :--- | :--- | :--- |
| **1. VetronicsSim-J1939** | [`bmc-vetronics-sim/`](bmc-vetronics-sim/README.md) | **Zırhlı Kara Araçları & Güç Grubu (BMC Savunma / BMC Power)** | Sıfır-heap **C11 SAE J1939 + ISO 14229 UDS**, C++20 500 kbps CAN 2.0B Arbitraj, 4 ECU (1500 HP ECU, TCU, 24V BMS, Gateway), ISO 26262 Limp-Home, Canlı Vetronics HUD & CAN Sniffer (`8/8` V&V test) |
| **2. SwarmSim-EW** | Kök dizin (aşağıda) | **Otonom Sürü İHA & Elektronik Harp (EW)** | **C++20** Deterministik Simülasyon, 4-Durumlu EKF + Mahalanobis GPS Spoofing Dedektörü, A\* Tehdit Kaçınma, RF Mesh, CBBA-lite Failover, Canlı Taktik C2 Harita (`7/7` V&V test) |

---

## Proje 2: SwarmSim-EW — Otonom Sürü İHA Görev & Elektronik Harp (EW) Simülatörü

[![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?style=flat-square&logo=cplusplus)](https://isocpp.org/)
[![CMake](https://img.shields.io/badge/Build-CMake%20%2B%20Ninja-064F8C?style=flat-square)](https://cmake.org/)
[![Tests](https://img.shields.io/badge/V%26V%20Tests-7%2F7%20Passed-2ea44f?style=flat-square)](#doğrulama-ve-benchmark-sonuçları)

**SwarmSim-EW**, Elektronik Harp (**RF Jamming, GPS Jamming, GPS Spoofing**) ve muharebe kayıpları altında otonom sürü İHA'ların (UAV Swarm) görev paylaşımını, seyrüseferini ve hayatta kalabilirliğini modelleyen **Modern C++20** tabanlı deterministik simülasyon motoru ve canlı **Taktik C2 Arayüzüdür**.

---

## Öne Çıkan Mühendislik Özellikleri

* **Deterministik C++20 Simülasyon Çekirdeği:** Sabit zaman adımlı (`dt = 50 ms`, 20 Hz) döngü, `Xoshiro256++` PRNG ve sıfır dış kütüphane bağımlılığı.
* **Güdüm, Seyrüsefer ve Kontrol (GNC):**
  * **4-Durumlu Kalman Filtresi (EKF) + INS Dead-Reckoning:** GPS kesildiğinde MEMS IMU drift modellemesiyle seyrüsefer devamlılığı ve canlı kovaryans belirsizliği takibi.
  * **Mahalanobis Ki-Kare GPS Spoofing Dedektörü:** Ani aldatıcı GPS koordinat kaydırmalarını reddederek sahte konuma sapmayı engeller.
  * **A\* Tehdit Kaçınmalı Rota Planlayıcı:** SAM Yasak Hava Sahalarından (No-Fly Zone) ve yüksek güçlü EW karıştırıcı çekirdeklerinden kaçınan, görüş hattı (LOS) sadeleştirmeli rota üretimi.
  * **Sürü İçi Çarpışma Önleme:** Sağ-el kuralı teğetsel bileşenli güvenli hız vektörü hesaplaması.
* **Elektronik Harp (EW) & RF Mesh Haberleşme:**
  * Log-distance RF yayılım ve SINR tabanlı paket kaybı modeli.
  * Jamming altında dinamik olarak bölünebilen mesh ağ kümeleri (BFS connected components).
* **Dağıtık Görev Dağıtımı & Muharebe Failover (CBBA-lite):**
  * Görev ortasında İHA kaybedildiğinde (`LOST`) veya batarya kritik seviyeye indiğinde (`RTB`) görevlerin komşu İHA'lar tarafından otonom devralınması.
* **Canlı Taktik Komuta Kontrol (C2) Ekranı:**
  * Gerçek zamanlı radar haritası, RF mesh hatları, A* rotaları, **gerçek konum vs EKF hayalet konum** farkı, haritaya tıklayarak canlı Jammer/Spoofer/Hedef ekleme ve tek tıkla İHA devre dışı bırakma.
* **Savunma Sanayii V&V Disiplini:**
  * Otomatik CTest doğrulama paketi (`7/7` senaryo & birim testi), NDJSON Blackbox kayıtçısı, [SRS](docs/SRS.md) ve [SDD](docs/SDD.md) dokümantasyonu.

---

## Mimari

```text
+-------------------------------------------------------------------+
|  C++20 Simülasyon Çekirdeği (swarmsim_core / swarmsim_engine)     |
|  - Physics (Kinematics, Turn-Rate, Battery)                       |
|  - EW (RF Path-Loss/SINR, RF Mesh, GPS Jammer & Spoofer)          |
|  - GNC (4-State EKF + INS + Spoof Gate, A* Planner, Avoidance)    |
|  - Swarm (Cluster-Scoped Auction Allocator + Failover)            |
|  - Deterministic Blackbox Recorder (NDJSON)                       |
+---------------------------------+---------------------------------+
                                  | NDJSON Stdin/Stdout (20 Hz)
                                  v
+-------------------------------------------------------------------+
|  Taktik C2 Arayüzü (ui/server.mjs + HTML5 Canvas Radar HUD)       |
|  - Canlı Harita, RF Mesh, Jammer Halkaları, EKF Drift Görseli     |
|  - İnteraktif EW Enjeksiyonu & Canlı Telemetri Grafikleri         |
+-------------------------------------------------------------------+
```

---

## Kurulum ve Çalıştırma

### 1. Derleme (CMake + Ninja + C++20)
```powershell
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

### 2. Doğrulama & Geçerleme Testleri (CTest)
```powershell
ctest --test-dir build --output-on-failure
# veya detaylı çıktı için:
.\build\swarmsim_tests.exe
```

### 3. Performans Benchmark & Headless Blackbox Kaydı
```powershell
# Standart EW Görevi Benchmark
.\build\swarmsim_engine.exe --benchmark --preset default --ticks 1500

# 100 İHA Stres Testi Benchmark
.\build\swarmsim_engine.exe --benchmark --preset stress --ticks 1000

# Deterministik Blackbox Kaydı
.\build\swarmsim_engine.exe --headless --preset default --ticks 1000 --blackbox blackbox_run.jsonl
```

### 4. Canlı Taktik C2 Web Arayüzünü Başlatma
```powershell
node ui/server.mjs
# Tarayıcıdan açın: http://127.0.0.1:8080
```

---

## Doğrulama ve Benchmark Sonuçları

| Test / Senaryo | Sonuç | Ölçülen Performans |
| :--- | :--- | :--- |
| **V&V-001 → V&V-007 (CTest)** | **7 / 7 PASS** | `0.11 s` toplam test süresi |
| **Standart EW Görevi (8 İHA, 10 Hedef, 3 Jammer)** | **10/10 Görev, 0 Çarpışma** | `0.0046 ms/tick` (**10,982x** gerçek zamanlı) |
| **100 İHA Yoğun Stres Testi (100 İHA, 40 Hedef)** | **Bütçe Altında (<50ms)** | `0.26 ms/tick` (**192x** gerçek zamanlı) |

---

## Teknik Dokümantasyon
* [Sistem Gereksinimleri Belgesi & İzlenebilirlik Matrisi (docs/SRS.md)](docs/SRS.md)
* [Yazılım Tasarım & Algoritma Belgesi (docs/SDD.md)](docs/SDD.md)
