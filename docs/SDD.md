# Yazılım Tasarım Belgesi (SDD) — SwarmSim-EW

## 1. Mimari Genel Bakış
`SwarmSim-EW`, deterministik ve yüksek performanslı bir **C++20 simülasyon çekirdeği** (`swarmsim_core`) ile bu çekirdekten tamamen ayrıştırılmış (decoupled) bir **Taktik C2 Web Arayüzü**nden oluşur.

### Katmanlı Modül Yapısı
1. **`core/`** — Temel veri tipleri (`Vec2`, `Uav`, `Task`, `Jammer`), `Xoshiro256++` deterministik PRNG ve sıfır-bağımlılık yüksek hızlı `JsonWriter`.
2. **`physics/`** — Sabit zaman adımlı kinematik entegratör (`KinematicsModel`), dönüş yarıçapı/oranı, ivme limitleri ve throttle bazlı batarya modeli.
3. **`ew/`** — RF log-distance yol kaybı ve SINR hesaplayıcı (`EwEnvironment`), dinamik RF Mesh bağlantılı bileşen (BFS cluster) topolojisi (`CommNetwork`), GPS Jammer & Spoofer sensör modeli.
4. **`gnc/`** —
   * **`EkfNavigator`**: 4-durumlu `[px, py, vx, vy]` Kalman Filtresi + sürüklenen MEMS IMU bias modeli + Mahalanobis Ki-Kare (`d^2 > 24.0`) GPS Spoofing reddetme kapısı.
   * **`PathPlanner`**: 8-yönlü ızgara tabanlı `A*` rota planlayıcı + EW tehdit maliyet haritası + görüş hattı (LOS) rota sadeleştirici.
   * **`CollisionAvoidance`**: Sağ-el kuralı teğetsel bileşenli sürü içi ayrım kuvveti + sert NFZ sınır itkisi.
5. **`swarm/`** — **`TaskAllocator`**: Her bağlı RF mesh kümesi (cluster) içinde bağımsız çalışan dağıtık açık artırma (CBBA-lite) görev dağıtıcısı ve otomatik `LOST`/`RTB` görev devralma (failover).
6. **`engine/`** — `SimulationEngine` sabit `dt = 50 ms` orkestratörü, senaryo ön ayarları ve `BlackboxRecorder` NDJSON telemetri kayıtçısı.
7. **`ui/`** — Sıfır dış bağımlılıklı Node.js HTTP + SSE köprüsü (`ui/server.mjs`) ve HTML5 Canvas 2D Taktik Hava Resmi arayüzü (`ui/public/`).

---

## 2. Kritik Algoritmik Tasarım Kararları

### 2.1 GPS Spoofing Tespiti (Mahalanobis Yenilik Kapısı)
GPS ölçümü `z_k` geldiğinde öngörülen konum `H x_pred` ile arasındaki yenilik vektörü `y_k = z_k - H x_pred` ve yenilik kovaryansı `S_k = H P_pred H^T + R` hesaplanır. Mahalanobis karesel uzaklığı:

$$d^2 = y_k^T S_k^{-1} y_k$$

2 serbestlik derecesi için `d^2 > 24.0` olduğunda ölçüm istatistiksel olarak tutarsız (aldatıcı GPS sıçraması) kabul edilir, füzyondan reddedilir, `gps_spoof_detected` bayrağı kaldırılır ve İHA güvenli şekilde INS ölü-hesap seyrüseferine devam eder.

### 2.2 Dağıtık RF Küme Bazlı Görev Paylaşımı
Merkezi bir sunucuya bağımlılık yerine, her simülasyon adımında RF Jammer etkisiyle bölünebilen mesh ağı BFS ile bağlı kümelere (connected components) ayrılır. Açık artırma teklif fonksiyonu her İHA için:

$$\text{Bid} = 450 \cdot \text{Priority} - \text{Distance} + 220 \cdot \text{Battery} - 120 \cdot \mathbb{I}_{\text{GPS-Denied}}$$

şeklinde hesaplanır. Bir İHA devre dışı kaldığında (`LOST`) veya düşük batarya nedeniyle `RTB` moduna geçtiğinde üzerindeki görev otomatik olarak `UNASSIGNED` durumuna düşer ve en yüksek teklifi veren komşu İHA tarafından devralınır.

### 2.3 Arayüz Ayrıştırma (Decoupling)
C++20 çekirdeği hiçbir GUI veya platform-bağımlı soket kütüphanesine bağlı değildir. Headless CLI, CI/CD doğrulama testleri ve benchmark'lar doğrudan saf C++ ikilisi üzerinde çalışır; canlı görselleştirme gerektiğinde `stdin/stdout` NDJSON akışı üzerinden C2 arayüzüne bağlanır.
