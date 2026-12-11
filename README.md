<div align="center">

# Self-Balancing Robot Berbasis ESP32 dengan Kendali PID Kaskade dan Remote Control Melalui HP

**Laporan Final Project Praktikum Sistem Tertanam (EMBED)**
**Kelompok 16**

<a href="assets/TeaserProyek.mp4"><img src="assets/TeaserProyek.gif" alt="Teaser proyek Self-Balancing Robot Kelompok 16" width="760"></a>

<sub>Animasi teaser diputar otomatis. Klik animasi untuk membuka versi video MP4 (assets/TeaserProyek.mp4). Versi halaman web interaktif dengan video autoplay tersedia pada berkas <a href="index.html">index.html</a> (lihat Lampiran C).</sub>

</div>

---

## Daftar Isi

1. [Judul dan Identitas Kelompok](#1-judul-dan-identitas-kelompok)
2. [Latar Belakang dan Tujuan](#2-latar-belakang-dan-tujuan)
3. [Spesifikasi Hardware dan Bill of Materials](#3-spesifikasi-hardware-dan-bill-of-materials)
4. [Arsitektur Sistem dan Wiring Diagram](#4-arsitektur-sistem-dan-wiring-diagram)
5. [Implementasi Metode](#5-implementasi-metode)
6. [Hasil Pengujian dan Data Eksperimen](#6-hasil-pengujian-dan-data-eksperimen)
7. [Analisis Kendala dan Evaluasi](#7-analisis-kendala-dan-evaluasi)
8. [Kesimpulan dan Video Demonstrasi](#8-kesimpulan-dan-video-demonstrasi)
9. [Lampiran](#9-lampiran)

Struktur repository:

```text
FP-Embed-SelfBalancingRobot-Kelompok16/
├── src/
│   └── main.ino                      Firmware utama robot
├── test/
│   ├── KalibrasiIMU/KalibrasiIMU.ino     Pengecekan MPU6500, orientasi sumbu, offset
│   └── PengujianMotor/PengujianMotor.ino Pengujian arah putar dan deadband PWM motor
├── assets/
│   ├── drawio/    Sumber seluruh diagram (format draw.io)
│   ├── model3d/   Berkas STL chassis tiga tingkat dan bracket motor
│   ├── wokwi/     diagram.json dan custom chip untuk simulasi wiring di Wokwi
│   ├── Diagram*.png                  Hasil ekspor diagram dari folder drawio
│   ├── GrafikSimulasi*.png, GrafikSerialPlotter*.png
│   ├── TeaserProyek.mp4, TeaserProyek.gif
│   └── RangkaianBreadboard.png, RangkaianBreadboard.mp4, VideoDemo.mp4
├── index.html                        Halaman laporan interaktif (GitHub Pages)
├── platformio.ini
└── README.md                         Laporan ini
```

---

## 1. Judul dan Identitas Kelompok

| Keterangan | Isi |
|---|---|
| Judul proyek | Self-Balancing Robot Berbasis ESP32 dengan Kendali PID Kaskade dan Remote Control Melalui HP |
| Mata kuliah | Praktikum Sistem Tertanam (EMBED) |
| Nomor kelompok | 16 |
| Repository | FP-Embed-SelfBalancingRobot-Kelompok16 |

| No | Nama | NRP | Pembagian Tugas Utama |
|---|---|---|---|
| 1 | Devi Putri Sekar Arum | 5024241049 | Perancangan mekanik (chassis 3D), firmware, dan kendali |
| 2 | Andre Adelfi Stevena | 5024241089| Perancangan elektronik dan wiring |
| 3 | Reidita Eirene Anastasia Katampuge | 5024241001 |  Perakitan komponen, pengujian, tuning, dan dokumentasi |

---

## 2. Latar Belakang dan Tujuan

### 2.1 Latar Belakang

Robot beroda dua yang berdiri tegak merupakan bentuk fisik dari **pendulum terbalik di atas roda** (*wheeled inverted pendulum*). Titik berat badan robot berada di atas sumbu roda, sehingga posisi tegak merupakan titik kesetimbangan yang **tidak stabil**. Gangguan kecil berupa kemiringan akan menghasilkan torsi gravitasi yang memperbesar kemiringan tersebut. Tanpa kendali aktif, robot pasti jatuh.

Untuk kemiringan kecil, persamaan gerak badan robot ketika roda ditahan dapat didekati dengan:

$$\left(I_b + m l^2\right)\ddot{\theta} = m g l\,\theta - \tau$$

dengan $\theta$ sudut kemiringan, $m$ massa badan, $l$ jarak titik berat ke sumbu roda, $I_b$ momen inersia badan terhadap titik beratnya, dan $\tau$ torsi motor. Tanpa torsi motor, solusi persamaan ini memuat suku $e^{pt}$ dengan

$$p = \sqrt{\frac{m g l}{I_b + m l^2}}$$

Nilai $p$ positif berarti kemiringan tumbuh secara eksponensial. Berdasarkan estimasi massa dan titik berat pada Subbab 3.4, diperoleh $m \approx 0{,}410$ kg, $l \approx 44{,}3$ mm, dan $I_b \approx 9{,}2 \times 10^{-4}$ kg m², sehingga $p \approx 10{,}2$ rad/s. Artinya, kemiringan menjadi dua kali lipat dalam waktu sekitar $\ln 2 / p \approx 68$ ms. Waktu tersebut menjadi dasar pemilihan periode kendali 5 ms (200 Hz), yaitu lebih dari 13 kali lebih cepat daripada waktu penggandaan kemiringan.

Robot harus mampu (1) mengukur kemiringan secara akurat walaupun sensor bising dan bergetar, (2) menghitung koreksi dengan cepat dan teratur, (3) menggerakkan roda ke arah jatuhnya badan agar titik tumpu kembali berada di bawah titik berat, serta (4) tetap seimbang ketika diperintah bergerak maju atau berbelok melalui HP.

### 2.2 Tujuan

1. Merancang dan merakit Self-Balancing Robot dua roda *differential* dengan lebar maksimum 20 cm dan tinggi maksimum 30 cm.
2. Mengimplementasikan akuisisi data IMU MPU6500 melalui I2C dan estimasi sudut dengan *complementary filter*.
3. Mengimplementasikan kendali umpan balik PID sudut dan PI kecepatan dalam struktur kaskade pada ESP32.
4. Menyediakan kendali jarak jauh melalui HP menggunakan WiFi access point dan halaman web.
5. Menguji, menganalisis, dan mendokumentasikan performa robot.

### 2.3 Target Performa

| Parameter | Target | Dasar penentuan |
|---|---|---|
| Berdiri tanpa penyangga | minimal 60 detik di titik biru | Syarat nilai 80 Bunker Challenge |
| Bergerak maju | mencapai Check Point 3 | Syarat nilai 100 |
| Amplitudo osilasi saat diam | kurang dari 2 derajat | Osilasi kecil menjaga motor di luar kondisi jenuh |
| Frekuensi loop kendali | 200 Hz stabil | Minimal 13 kali lebih cepat dari dinamika jatuh (Subbab 2.1) |
| Waktu henti aman saat jatuh | motor mati jika kemiringan lebih dari 40 derajat | Melindungi motor, driver, dan baterai |
| Kehilangan sinyal remote | robot diam di tempat setelah 0,6 detik | Mencegah robot melaju tanpa kendali |

---

## 3. Spesifikasi Hardware dan Bill of Materials

### 3.1 Spesifikasi Umum Robot

| Parameter | Nilai | Keterangan |
|---|---|---|
| Penggerak | 2 roda *differential*, motor TT gearbox kuning | Sesuai spesifikasi wajib |
| Lebar total | sekitar 190 mm | Batas 200 mm, diukur dari sisi luar roda kiri ke sisi luar roda kanan |
| Tinggi total | sekitar 160 mm dari lantai | Batas 300 mm |
| Susunan | Motor di bawah base, lalu base, deck tengah, dan deck atas | Tiang 37 mm (base ke deck tengah) dan 45 mm (deck tengah ke deck atas) |
| Massa total estimasi | sekitar 474 g | Lihat Subbab 3.4, wajib dikonfirmasi dengan timbangan |
| Diameter roda | 65 mm | Roda standar motor TT |
| Mikrokontroler | ESP32 DevKit V1 (ESP32-WROOM-32), 240 MHz, dua inti | |
| Sensor | MPU6500 (modul GY-6500), accelerometer dan gyroscope 3 sumbu | |
| Sumber daya | 2 sel 18650 seri (2S), 7,4 V nominal, 8,4 V penuh | Dengan BMS 2S |
| Remote control | HP melalui WiFi access point ESP32 dan browser | Tanpa aplikasi tambahan |

### 3.2 Spesifikasi Motor TT Gearbox Kuning

| Parameter | Nilai |
|---|---|
| Tegangan kerja | 3 sampai 6 V |
| Arus tanpa beban | 150 mA pada 3 V, 200 mA pada 6 V |
| Kecepatan tanpa beban | 90 rpm (plus minus 10 persen) pada 3 V, 200 rpm (plus minus 10 persen) pada 6 V |
| Dimensi | 70 mm x 37 mm x 22 mm |
| Poros | bentuk D, keluar di kedua sisi gearbox |
| Rasio gearbox | 1:48 |

Dengan roda 65 mm dan tegangan efektif motor sekitar 5,4 V (Subbab 4.6), kecepatan tanpa beban maksimum sekitar

$$v_{maks} \approx \pi \times 0{,}065 \times \frac{200 \times 5{,}4/6}{60} \approx 0{,}61\ \text{m/s}$$

Kecepatan ini cukup untuk lintasan uji, tetapi menunjukkan bahwa ruang koreksi motor terbatas. Karena itu, kecepatan maju dari joystick dibatasi parameter `maxSpeed` agar sebagian kapasitas motor tetap tersedia untuk menjaga keseimbangan.

### 3.3 Bill of Materials (BOM)

Harga di bawah ini merupakan **estimasi harga pasar daring**. Kolom harga wajib diperbarui dengan harga pada nota pembelian aktual sebelum laporan dikumpulkan.

| No | Komponen | Spesifikasi | Jumlah | Harga Satuan (Rp) | Subtotal (Rp) |
|---|---|---|---|---|---|
| 1 | ESP32 DevKit V1 | 30 pin, ESP32-WROOM-32 | 1 | Pinjam | Pinjam |
| 2 | Modul IMU GY-6500 | MPU6500, I2C | 1 | Pinjam | Pinjam |
| 3 | Driver motor L298N | Dual H-bridge, 2 A per kanal | 1 | Pinjam | Pinjam |
| 4 | Regulator LM2596 | Step-down, keluaran disetel 5,0 V | 1 | 15.000 | 15.000 |
| 5 | Motor TT gearbox kuning | 3 sampai 6 V, rasio 1:48 | 2 | 12.000 | 24.000 |
| 6 | Roda motor TT | Diameter 65 mm | 2 | 6.000 | 12.000 |
| 7 | Baterai Li-ion 18650 | 3,7 V | 2 | 25.000 | 50.000 |
| 8 | Holder baterai 1 sel | 1 x 18650, depan dan belakang | 2 | 4.000 | 8.000 |
| 9 | BMS 2S | Proteksi 7,4 V | 1 | 12.000 | 12.000 |
| 10 | Saklar rocker KCD1 | 2 kaki, ON/OFF | 1 | 2.500 | 2.500 |
| 11 | PCB bolong | 5 x 7 cm | 1 | 7.000 | 7.000 |
| 12 | Header female | 1 x 15 pin | 2 | 3.000 | 6.000 |
| 13 | Kapasitor elektrolit C1 | 470 µF 16 V | 1 | 1.500 | 1.500 |
| 14 | Kapasitor elektrolit C2 | 100 µF, minimal 10 V | 1 | 1.000 | 1.000 |
| 15 | Spacer, baut, dan mur M3 | Spacer M-F 10 mm, baut M3x8 (8 buah), baut M3x30 (8 buah), mur M3 | 1 set | 25.000 | 25.000 |
| 16 | Kabel silikon | 20 sampai 22 AWG, merah dan hitam | 1 set | 15.000 | 15.000 |
| 17 | Kabel jumper dupont | 26 AWG | 1 set | 10.000 | 10.000 |
| 18 | Filamen PLA | Chassis tiga tingkat dan dua bracket motor, sekitar 120 g | 1 | 30.000 | 30.000 |
| 19 | Perlengkapan pemasangan | Double tape busa, cable tie, klip kabel, busa peredam | 1 set | 10.000 | 10.000 |
| | **Total Pengeluaran** | | | | **229.000** |

### 3.4 Estimasi Massa dan Titik Berat

Massa dan posisi titik berat diestimasi dari dimensi desain chassis dan massa tipikal setiap komponen. Tinggi diukur dari sumbu roda. Posisi horizontal bernilai positif ke arah depan robot. Nilai pada tabel ini merupakan estimasi perancangan dan wajib dikonfirmasi dengan menimbang robot setelah dirakit.

| Kelompok massa | Massa (g) | Tinggi titik berat dari sumbu roda (mm) | Posisi horizontal (mm) |
|---|---|---|---|
| Base dan dua bracket motor (PLA) | 55 | 12 | 0 |
| Deck tengah dan tiang 37 mm (PLA) | 35 | 45 | 0 |
| Deck atas dan tiang 45 mm (PLA) | 30 | 95 | 0 |
| Dua sel 18650 dan dua holder | 108 | 28 | 0 |
| Dua motor TT (badan menghadap ke belakang) | 60 | 0 | -25 |
| BMS 2S | 5 | 68 | 0 |
| L298N, spacer 10 mm, C1 | 32 | 75 | 0 |
| ESP32, MPU6500, PCB, LM2596, saklar, C2 | 45 | 118 | 0 |
| Kabel, baut, dan mur | 40 | 50 | 0 |
| **Total badan (tanpa roda)** | **410** | **44,3** | **-3,7** |
| Dua roda | 64 | 0 (sumbu roda) | 0 |

Titik berat badan dihitung sebagai rata rata tertimbang:

$$l = \frac{\sum m_i h_i}{\sum m_i} \approx \frac{18{.}159}{410} \approx 44{,}3\ \text{mm}, \qquad x = \frac{\sum m_i x_i}{\sum m_i} \approx \frac{-1{.}500}{410} \approx -3{,}7\ \text{mm}$$

Hasil perhitungan menunjukkan dua hal.

1. **Titik berat badan berada sekitar 44 mm di atas sumbu roda.** Motor dipasang di bawah base dan baterai diletakkan langsung di atas base, sehingga dua kelompok massa terberat (168 g) berada pada ketinggian 0 sampai 28 mm dari sumbu roda.
2. **Titik berat bergeser sekitar 3,7 mm ke belakang.** Penyebabnya adalah badan motor TT yang menghadap ke belakang, sedangkan poros roda berada di ujung depan gearbox. Agar titik berat tepat di atas sumbu roda, badan robot perlu condong sekitar $\arctan(3{,}7/44{,}3) \approx 5$ derajat ke depan. Pergeseran ini dikompensasi oleh parameter `angleOffset` (setpoint) melalui tombol **Set tegak** pada HP.

**Alasan peletakan massa berat di bawah.** Torsi gravitasi yang harus dilawan motor sebanding dengan $m g l \sin\theta$. Dengan $l$ kecil, torsi yang dibutuhkan untuk kemiringan yang sama juga kecil, sehingga motor TT yang torsinya terbatas tidak cepat jenuh. Konsekuensinya, nilai $p$ meningkat dan robot jatuh lebih cepat. Konsekuensi ini dapat ditangani karena loop kendali berjalan pada 200 Hz. Dengan demikian, untuk aktuator bertorsi kecil, menurunkan titik berat lebih menguntungkan daripada memperlambat dinamika.

---

## 4. Arsitektur Sistem dan Wiring Diagram

### 4.1 Diagram Blok Sistem

![Diagram blok sistem](assets/DiagramBlokSistem.png)

Warna merah dan oranye menunjukkan jalur daya, biru dan hijau menunjukkan sinyal dan data, sedangkan garis putus putus menunjukkan komunikasi nirkabel. ESP32 menjadi pusat sistem: membaca MPU6500 melalui I2C, menghitung kendali, mengirim PWM dan sinyal arah ke L298N, serta melayani HP melalui WiFi. Sumber diagram: [`assets/drawio/DiagramBlokSistem.drawio`](assets/drawio/DiagramBlokSistem.drawio).

### 4.2 Wiring Diagram Lengkap

![Wiring lengkap Self-Balancing Robot](assets/DiagramWiringLengkap.png)

Sumber diagram: [`assets/drawio/DiagramWiringLengkap.drawio`](assets/drawio/DiagramWiringLengkap.drawio). Kecepatan motor diatur menggunakan PWM pada pin **ENA (D25)** dan **ENB (D13)**, sedangkan arah putar diatur oleh IN1 sampai IN4. Konfigurasi ini dipilih di firmware dengan `DRIVER_MODE = MODE_EN_PWM`.

Wiring yang sama juga tersedia sebagai proyek Wokwi pada folder [`assets/wokwi/`](assets/wokwi) (lihat Lampiran B). Tangkapan layar dari Wokwi disimpan sebagai `assets/WiringWokwi.png`.

![Wiring pada simulator Wokwi](assets/WiringWokwi.png)

### 4.3 Tabel Pinout ESP32

| Pin ESP32 | GPIO | Tersambung ke | Fungsi | Konstanta di kode |
|---|---|---|---|---|
| D25 | 25 | L298N ENA | PWM kecepatan motor kiri | `PIN_ENA` |
| D26 | 26 | L298N IN1 | Arah motor kiri | `PIN_IN1` |
| D27 | 27 | L298N IN2 | Arah motor kiri | `PIN_IN2` |
| D33 | 33 | L298N IN3 | Arah motor kanan | `PIN_IN3` |
| D32 | 32 | L298N IN4 | Arah motor kanan | `PIN_IN4` |
| D13 | 13 | L298N ENB | PWM kecepatan motor kanan | `PIN_ENB` |
| D21 | 21 | MPU6500 SDA | Data I2C | `PIN_SDA` |
| D22 | 22 | MPU6500 SCL | Clock I2C | `PIN_SCL` |
| D2 | 2 | LED biru pada papan | Indikator status | `PIN_LED` |
| VIN | | LM2596 OUT+ | Masukan 5,0 V | |
| GND (kolom kiri) | | LM2596 OUT- | Ground | |
| 3V3 | | MPU6500 VCC | Keluaran 3,3 V untuk sensor | |
| GND (kolom kanan) | | MPU6500 GND | Ground | |

**Alasan pemilihan pin.**

1. GPIO 25, 26, 27, 32, 33, dan 13 merupakan pin keluaran biasa yang tidak berfungsi sebagai *strapping pin*. Pin *strapping* (GPIO 0, 2, 5, 12, 15) dihindari untuk sinyal motor karena level logikanya saat boot menentukan mode kerja ESP32. GPIO 12 secara khusus menentukan tegangan flash, sehingga beban eksternal pada pin tersebut dapat menggagalkan boot.
2. GPIO 34 sampai 39 tidak dipakai untuk motor karena hanya dapat berfungsi sebagai masukan. GPIO 6 sampai 11 tidak dipakai karena terhubung ke memori flash internal.
3. GPIO 21 dan 22 adalah pin I2C bawaan pustaka Wire, sehingga kabel I2C mengikuti tata letak standar.
4. Level logika HIGH ESP32 sebesar 3,3 V dibaca dengan benar oleh L298N karena tegangan masukan HIGH minimum L298 adalah 2,3 V menurut datasheet.

### 4.4 Daftar Seluruh Kabel

<details>
<summary><b>Klik untuk membuka tabel 29 kabel</b></summary>

Kolom jalur fisik merujuk pada penanda yang tercetak pada chassis (Subbab 4.7). Jalur A dan B adalah jalur kabel motor kiri dan kanan, jalur D adalah jalur daya dari BMS menuju deck atas, dan slot tengah adalah jalur kabel sinyal dari ESP32 ke L298N.

| No | Dari | Ke | Fungsi | Warna kabel | Jalur fisik | Jenis kabel |
|---|---|---|---|---|---|---|
| 1 | Sel depan B1 (-) | BMS B- | B- | hitam | lubang tengah base | silikon 20 sampai 22 AWG |
| 2 | Sel depan B1 (+) | Sel belakang B2 (-) | sambungan seri | jumper pendek | ujung kiri base | silikon 20 sampai 22 AWG |
| 3 | Titik seri B1+ dan B2- | BMS BM | BM | putih | lubang tengah base | 22 AWG |
| 4 | Sel belakang B2 (+) | BMS B+ | B+ | merah | lubang tengah base | silikon 20 sampai 22 AWG |
| 5 | BMS P+ | Saklar kaki 1 | VBAT | merah | jalur D, lubang sisi kiri deck atas | silikon 20 AWG |
| 6 | Saklar kaki 2 | L298N 12V | VBAT | merah | jalur D, turun ke deck tengah | silikon 20 AWG |
| 7 | Saklar kaki 2 (cabang) | LM2596 IN+ | VBAT | merah | deck atas | 22 AWG |
| 8 | BMS P- | L298N GND | GND | hitam | deck tengah | silikon 20 AWG |
| 9 | BMS P- (cabang) | LM2596 IN- | GND | hitam | jalur D | 22 AWG |
| 10 | C1 470 µF kaki (+) | L298N 12V | VBAT | | direbahkan di depan L298N | kaki kapasitor |
| 11 | C1 470 µF kaki (-) bergaris | L298N GND | GND | | direbahkan di depan L298N | kaki kapasitor |
| 12 | LM2596 OUT+ | ESP32 VIN | 5 V | oranye atau merah | deck atas | 22 AWG |
| 13 | LM2596 OUT- | ESP32 GND kiri | GND | hitam | deck atas | 22 AWG |
| 14 | C2 100 µF kaki (+) | ESP32 VIN | 5 V | | PCB bolong, dekat VIN | kaki kapasitor |
| 15 | C2 100 µFkaki (-) bergaris | ESP32 GND kiri | GND | | PCB bolong, dekat VIN | kaki kapasitor |
| 16 | ESP32 D25 | L298N ENA (pin sinyal) | ENA PWM | biru | slot tengah | dupont 26 AWG |
| 17 | ESP32 D26 | L298N IN1 | IN1 | ungu | slot tengah | dupont 26 AWG |
| 18 | ESP32 D27 | L298N IN2 | IN2 | toska | slot tengah | dupont 26 AWG |
| 19 | ESP32 D33 | L298N IN3 | IN3 | hijau | slot tengah | dupont 26 AWG |
| 20 | ESP32 D32 | L298N IN4 | IN4 | merah muda | slot tengah | dupont 26 AWG |
| 21 | ESP32 D13 | L298N ENB (pin sinyal) | ENB PWM | cokelat | slot tengah | dupont 26 AWG |
| 22 | ESP32 3V3 | MPU6500 VCC | 3,3 V | merah | PCB bolong | kabel tunggal atau dupont |
| 23 | ESP32 GND kanan | MPU6500 GND | GND | hitam | PCB bolong | kabel tunggal atau dupont |
| 24 | ESP32 D22 | MPU6500 SCL | SCL | kuning | PCB bolong | kabel tunggal atau dupont |
| 25 | ESP32 D21 | MPU6500 SDA | SDA | hijau | PCB bolong | kabel tunggal atau dupont |
| 26 | L298N OUT1 | Motor kiri terminal 1 | motor A | sesuai kabel motor | jalur A, klip A | silikon 22 AWG |
| 27 | L298N OUT2 | Motor kiri terminal 2 | motor A | sesuai kabel motor | jalur A, klip A | silikon 22 AWG |
| 28 | L298N OUT3 | Motor kanan terminal 1 | motor B | sesuai kabel motor | jalur B, klip B | silikon 22 AWG |
| 29 | L298N OUT4 | Motor kanan terminal 2 | motor B | sesuai kabel motor | jalur B, klip B | silikon 22 AWG |

Warna kabel daya mengikuti konvensi merah untuk positif dan hitam untuk GND. Kabel BM berwarna putih agar tidak tertukar dengan B- dan B+ saat disolder ke BMS.

</details>

### 4.5 Konfigurasi Jumper L298N

| Bagian L298N | Posisi | Alasan |
|---|---|---|
| Jumper ENA | dilepas | Pin ENA dipakai untuk PWM dari D25 |
| Jumper ENB | dilepas | Pin ENB dipakai untuk PWM dari D13 |
| Jumper 5V-EN | terpasang | Logika L298N memakai regulator 5 V bawaan modul |
| Terminal 5V | kosong | Tidak disambung ke LM2596 agar dua regulator tidak saling melawan |

Setelah jumper ENA dilepas, terdapat dua pin terbuka: pin **ENA** (sinyal) dan pin **+5V** di sebelahnya. Kabel dari D25 harus masuk ke pin ENA. Jika masuk ke pin +5V, motor tidak menerima PWM dan GPIO ESP32 dapat rusak karena menerima 5 V. Hal yang sama berlaku untuk ENB dan D13. Cara pengecekan: nyalakan modul, lalu ukur kedua pin terhadap GND dengan multimeter. Pin +5V terbaca sekitar 5 V walaupun ESP32 belum disambung, sedangkan pin ENA terbaca sekitar 0 V.

Tabel kebenaran satu kanal (motor kanan identik dengan ENB, IN3, IN4):

| ENA (D25) | IN1 | IN2 | Kondisi motor kiri |
|---|---|---|---|
| PWM | HIGH | LOW | Maju, kecepatan sebanding duty cycle |
| PWM | LOW | HIGH | Mundur, kecepatan sebanding duty cycle |
| LOW | bebas | bebas | Berhenti dan berputar bebas (*coast*) |

### 4.6 Manajemen Daya

![Diagram manajemen daya](assets/DiagramAlurDaya.png)

Sumber diagram: [`assets/drawio/DiagramAlurDaya.drawio`](assets/drawio/DiagramAlurDaya.drawio).

| Aspek | Penjelasan dan alasan |
|---|---|
| Sumber | Dua sel 18650 seri memberikan 7,4 V nominal. Tegangan ini dipilih karena L298N memiliki jatuh tegangan sekitar 2 V pada transistor bipolarnya, sehingga motor 3 sampai 6 V masih menerima sekitar 4,5 sampai 6,5 V. Satu sel (3,7 V) tidak cukup, sedangkan 3S (11,1 V) berisiko melebihi tegangan motor. |
| Batas pengosongan | Baterai tidak digunakan di bawah 6,0 V (3,0 V per sel) agar umur sel terjaga. BMS memutus arus di sekitar batas ini. |
| Proteksi | BMS 2S memutus arus saat *overcharge*, *overdischarge*, dan hubung singkat. Kabel BM menyeimbangkan tegangan kedua sel. |
| Jalur motor | VBAT langsung masuk ke terminal 12V L298N tanpa regulator agar arus puncak motor tidak dibatasi regulator. PWM dibatasi `PWM_LIMIT = 1000` dari 1023 untuk menyisakan waktu *off* minimum pada driver. |
| Logika L298N | Memakai regulator 5 V bawaan modul (78M05) dengan jumper 5V-EN terpasang. Regulator ini memerlukan masukan sekitar 7 V agar keluarannya tetap 5 V. Saat baterai melemah, logika L298N dapat turun mendekati batas minimum 4,5 V sehingga motor tersendat. Kondisi ini menjadi indikator bahwa baterai perlu diisi ulang. |
| Logika ESP32 | LM2596 (efisiensi sekitar 80 sampai 90 persen) menurunkan VBAT menjadi 5,0 V untuk pin VIN. Regulator AMS1117 pada papan ESP32 menghasilkan 3,3 V. Regulator *switching* dipilih karena regulator linear dari 8,4 V ke 5 V akan membuang daya sekitar 0,5 W menjadi panas pada arus WiFi 150 mA. |
| Peredam lonjakan | C1 470 µF di terminal 12V L298N menyuplai arus sesaat saat motor berbalik arah, sehingga tegangan baterai tidak turun tajam akibat induktansi kabel. C2 (100 sampai 470 µF) di VIN ESP32 menyuplai lonjakan arus saat pengiriman WiFi (hingga sekitar 400 mA) agar ESP32 tidak *brownout reset*. |
| Common ground | Semua GND (BMS P-, L298N, LM2596, ESP32, MPU6500) disatukan. Tanpa referensi bersama, level sinyal ENA, ENB, dan IN tidak terdefinisi bagi L298N. |
| Pengisian | Menggunakan charger 2S 8,4 V pada P+ dan P- BMS dalam kondisi saklar OFF. |

Estimasi konsumsi daya:

| Beban | Arus tipikal | Keterangan |
|---|---|---|
| ESP32 dengan WiFi AP aktif | sekitar 120 sampai 240 mA pada 3,3 V | Setara sekitar 0,1 A dari baterai melalui LM2596 |
| MPU6500 | sekitar 3,7 mA | Dapat diabaikan |
| Dua motor TT saat menyeimbangkan | sekitar 0,3 sampai 1,0 A total | Bergantung amplitudo koreksi |
| **Total rata rata** | **sekitar 0,5 sampai 1,1 A** | |

Dengan kapasitas sel tipikal 2000 mAh, waktu operasi diperkirakan $t \approx 2000/1100 \approx 1{,}8$ jam sampai $2000/500 = 4$ jam. Nilai ini merupakan estimasi teoretis dan perlu diverifikasi dengan pengukuran.

### 4.7 Desain Mekanik dan Penempatan Komponen

Chassis terdiri atas base, deck tengah, dan deck atas hasil cetak 3D, ditambah dua bracket motor. Motor dipasang di bawah base, sedangkan komponen lain disusun bertingkat di atasnya.

![Penempatan komponen tampak samping](assets/DiagramPenempatanKomponen.png)

Sumber diagram: [`assets/drawio/DiagramPenempatanKomponen.drawio`](assets/drawio/DiagramPenempatanKomponen.drawio).

| Tingkat | Komponen | Cara pemasangan | Alasan |
|---|---|---|---|
| Bawah base | Dua motor TT kuning dan dua roda | Setiap motor dijepit satu bracket. Bracket dibaut ke base dengan 4 baut M3x8, motor dibaut ke bracket dengan 4 baut M3x30. Badan motor menghadap ke belakang. Roda dipasang pada poros kiri dan kanan. Kabel motor naik melalui lubang bulat di sisi dalam bracket. | Motor (60 g) berada setinggi sumbu roda sehingga titik berat turun. Bracket menahan motor dari dua sisi sehingga gearbox tidak bergeser saat motor berbalik arah. |
| Base (tingkat 1) | Dua holder 18650 satu sel, depan dan belakang | Kedua sel disambung seri dengan jumper pendek di ujung kiri. Kabel B- (hitam), BM (putih), dan B+ (merah) naik ke BMS melalui lubang tengah. Kabel motor A (kiri) dan B (kanan) dilewatkan di sisi base lalu naik ke deck tengah melalui lubang depan. Tiang 37 mm di empat pojok. | Baterai (108 g) merupakan massa terbesar dan diletakkan paling rendah. Penempatan depan dan belakang yang simetris menjaga titik berat dekat sumbu roda. |
| Deck tengah (tingkat 2) | BMS 2S, L298N, C1 470 µF | BMS di kantong sisi kiri. L298N di tengah di atas spacer 10 mm, terminal OUT menghadap motor, heatsink terbuka. C1 direbahkan di depan L298N dengan kaki langsung ke terminal 12V dan GND. Klip kabel A dan B, serta slot tengah untuk kabel sinyal ke ESP32. Tiang 45 mm. | BMS dekat L298N sebagai beban arus terbesar sehingga kabel arus besar pendek. C1 yang direbahkan menjaga kaki kapasitor tetap pendek dan tidak tersenggol deck atas. |
| Deck atas (tingkat 3) | PCB bolong berisi ESP32 dan MPU6500, C2, LM2596, saklar | PCB dipasang di atas spacer. MPU6500 di tengah PCB, tepat di atas sumbu roda, dialasi busa. C2 dekat pin VIN ESP32. LM2596 di kantong sisi kanan dengan double tape. Saklar ON/OFF di pojok kiri belakang. Kabel daya dari BMS naik melalui lubang sisi kiri deck (jalur D). | MPU6500 di atas sumbu roda tidak menerima komponen percepatan vertikal akibat rotasi badan, sehingga sudut accelerometer lebih bersih. LM2596 dekat VIN ESP32 sehingga kabel 5 V pendek. Saklar di pojok belakang mudah dijangkau dan jauh dari roda. |

Penanda **A**, **B**, dan **D** tercetak pada chassis sebagai panduan jalur kabel: A untuk kabel motor kiri, B untuk kabel motor kanan, dan D untuk jalur daya dari BMS ke deck atas. Pemisahan jalur ini menjauhkan kabel motor yang membawa arus PWM dari kabel I2C sehingga gangguan elektromagnetik pada sensor berkurang.

Dimensi total robot adalah **lebar sekitar 190 mm** dan **tinggi sekitar 160 mm**, sehingga memenuhi batas 200 x 300 mm. Badan motor TT setebal 22 mm berada di sekitar sumbu roda, sehingga jarak bebas bawah robot sekitar $32{,}5 - 11 \approx 21$ mm untuk roda berdiameter 65 mm.

Berkas desain cetak 3D disimpan pada folder [`assets/model3d/`](assets/model3d):

| Berkas | Isi |
|---|---|
| `ChassisBase.stl` | Base dengan dudukan dua holder 18650, lubang tengah kabel baterai, lubang depan kabel motor, tiang 37 mm, penanda A, B, D |
| `BracketMotorTT.stl` | Bracket penjepit motor TT (dicetak dua buah) |
| `ChassisDeckTengah.stl` | Deck tengah dengan kantong BMS, dudukan L298N, klip kabel, slot tengah, tiang 45 mm |
| `ChassisDeckAtas.stl` | Deck atas dengan dudukan PCB, kantong LM2596, lubang saklar, lubang jalur D, klip kabel |

Berkas STL dapat diputar dan diperbesar langsung di GitHub dengan membuka berkasnya.

### 4.8 Langkah Perakitan

<details open>
<summary><b>Langkah perakitan mekanik dan elektronik</b></summary>

**Tahap A. Pencetakan**

1. Cetak base, deck tengah, deck atas, dan dua bracket motor dengan PLA, tinggi lapisan 0,2 mm, tiga dinding, dan infill 25 sampai 30 persen. Infill tersebut cukup kaku untuk menahan getaran motor dengan massa yang tetap ringan.
2. Bersihkan lubang baut dengan bor 3 mm agar baut M3 masuk tanpa membuat plastik retak.

**Tahap B. Bawah base: motor dan roda**

3. Solder kabel silikon 22 AWG ke kedua terminal setiap motor sebelum motor dipasang, karena ruang solder sempit setelah motor terpasang. Sisakan panjang kabel yang cukup untuk mencapai terminal L298N di deck tengah.
4. Jepit setiap motor dengan bracket menggunakan 4 baut M3x30 dan mur. Badan motor menghadap ke belakang.
5. Baut setiap bracket ke bagian bawah base menggunakan 4 baut M3x8.
6. Masukkan kabel motor melalui lubang bulat di sisi dalam bracket.
7. Pasang roda kuning pada poros kiri dan kanan.

**Tahap C. Base: baterai dan jalur kabel**

8. Pasang holder 18650 depan dan belakang di atas base. Jangan memasang sel baterai terlebih dahulu.
9. Sambungkan kutub (+) holder depan ke kutub (-) holder belakang dengan jumper pendek di ujung kiri.
10. Siapkan tiga kabel baterai: B- (hitam) dari kutub (-) holder depan, BM (putih) dari titik jumper seri, dan B+ (merah) dari kutub (+) holder belakang. Naikkan ketiganya melalui lubang tengah base.
11. Lewatkan kabel motor kiri melalui jalur A dan kabel motor kanan melalui jalur B di sisi base, lalu naikkan melalui lubang depan.

**Tahap D. Deck tengah: BMS, L298N, C1**

12. Pasang deck tengah pada tiang 37 mm menggunakan baut M3.
13. Tempelkan BMS di kantong sisi kiri. Solder kabel baterai berurutan: B- terlebih dahulu, lalu BM, lalu B+. Urutan ini memastikan BMS selalu memiliki referensi ground sebelum menerima tegangan sel.
14. Pasang empat spacer M-F 10 mm, lalu baut L298N di atasnya. Terminal OUT menghadap ke motor dan heatsink dibiarkan terbuka, karena L298N membuang daya sekitar $2\ \text{V} \times I_{motor}$ per kanal menjadi panas.
15. Lepas jumper ENA dan ENB, biarkan jumper 5V-EN terpasang (Subbab 4.5).
16. Rebahkan C1 470 µF di depan L298N. Kaki panjang (+) ke terminal 12V dan sisi bergaris (-) ke terminal GND.
17. Kunci kabel motor pada klip A dan klip B, lalu sambungkan ke OUT1 dan OUT2 (kiri) serta OUT3 dan OUT4 (kanan).
18. Sambungkan P- BMS ke terminal GND L298N. Siapkan kabel P+ dan cabang P- untuk naik ke deck atas melalui jalur D.

**Tahap E. Deck atas: PCB, LM2596, saklar**

19. Solder header female untuk ESP32 dan header untuk MPU6500 pada PCB bolong. Posisikan MPU6500 di tengah PCB sehingga berada tepat di atas sumbu roda setelah dirakit, lalu alasi dengan busa peredam tipis agar getaran motor frekuensi tinggi teredam sebelum mencapai sensor.
20. Solder jalur I2C dan daya MPU6500 (3V3, GND, SDA D21, SCL D22) pada PCB.
21. Solder C2 (100 sampai 470 µF) di dekat pin VIN dan GND ESP32 dengan polaritas yang benar.
22. Tempelkan LM2596 di kantong sisi kanan dengan double tape busa tebal. Pastikan sisi solder di bawah LM2596 tidak bersentuhan dengan logam.
23. Pasang saklar ON/OFF di pojok kiri belakang.
24. Naikkan kabel P+ dan P- dari BMS melalui lubang sisi kiri deck (jalur D). P+ ke kaki saklar, kaki saklar lainnya ke terminal 12V L298N dan IN+ LM2596. P- ke IN- LM2596. Kunci kabel pada klip.
25. Turunkan enam kabel sinyal (ENA, IN1 sampai IN4, ENB) melalui slot tengah menuju header logika L298N.
26. Pasang deck atas pada tiang 45 mm, lalu pasang PCB di atas spacer. ESP32 belum dipasang pada header.

**Tahap F. Pemeriksaan sebelum daya pertama**

27. Ukur hambatan antara VBAT dan GND dengan saklar OFF. Nilainya tidak boleh mendekati 0 ohm.
28. Pastikan jumper ENA dan ENB dilepas, jumper 5V-EN terpasang, dan terminal 5V L298N kosong.
29. Pastikan kabel D25 dan D13 masuk ke pin sinyal ENA dan ENB, bukan pin +5V.
30. Periksa polaritas C1 dan C2.
31. Masukkan kedua sel 18650 ke holder sesuai tanda polaritas. Ukur tegangan P+ terhadap P- (harus 6,0 sampai 8,4 V).
32. Nyalakan saklar, lalu putar trimpot LM2596 hingga keluarannya 5,0 V pada multimeter. Langkah ini dilakukan sebelum ESP32 dipasang agar ESP32 tidak menerima tegangan berlebih.
33. Matikan saklar, pasang ESP32 pada header, lalu nyalakan kembali dan pastikan LED papan menyala.
34. Rapikan kabel dengan klip dan cable tie. Kabel daya dan kabel motor tetap berada di jalurnya masing masing, terpisah dari kabel I2C.

</details>

---

## 5. Implementasi Metode

### 5.1 Arsitektur Perangkat Lunak

Firmware [`src/main.ino`](src/main.ino) ditulis dalam framework Arduino untuk ESP32 dan tidak memerlukan pustaka tambahan. Pustaka yang digunakan (Wire, WiFi, WebServer, Preferences) merupakan bawaan core ESP32 versi 2.x maupun 3.x.

| Bagian | Isi | Alasan |
|---|---|---|
| Konfigurasi | Pin, mode driver, orientasi sumbu MPU, deadband dan arah motor, batas kendali, nama WiFi | Seluruh konstanta berada di awal berkas agar hasil kalibrasi mudah dipindahkan |
| Sensor | Akses register MPU6500 langsung melalui I2C, kalibrasi bias gyroscope | Tanpa pustaka pihak ketiga, waktu baca dapat diprediksi |
| Motor | PWM LEDC 1 kHz 10 bit, kompensasi deadband per motor | Motor kiri dan kanan memiliki deadband berbeda |
| Kendali | PID sudut 200 Hz dan PI kecepatan 40 Hz | Struktur kaskade (Subbab 5.4) |
| Task kendali | FreeRTOS task pada core 1, prioritas 3, periode tetap 5 ms dengan `vTaskDelayUntil` | Periode sampling tidak terganggu oleh WiFi yang berjalan di core 0 |
| Parameter | Tabel parameter dengan batas nilai, disimpan di flash melalui Preferences | Tuning dari HP tetap tersimpan setelah robot dimatikan |
| Remote HP | WiFi access point dan web server dengan joystick, grafik, dan slider tuning | Tidak memerlukan aplikasi tambahan di HP |
| Serial | Perintah teks dan data Serial Plotter 50 Hz | Cadangan tuning tanpa HP dan sumber grafik laporan |

Urutan eksekusi saat robot dinyalakan (kiri) dan satu siklus task kendali setiap 5 ms (kanan):

![Diagram alur program](assets/DiagramAlurProgram.png)

Sumber diagram: [`assets/drawio/DiagramAlurProgram.drawio`](assets/drawio/DiagramAlurProgram.drawio).

Motor dimatikan sebelum proses lain agar roda tidak berputar acak akibat pin yang belum terdefinisi saat boot.

### 5.2 Akuisisi Data IMU

Konfigurasi register MPU6500 yang digunakan:

| Register | Nilai | Arti | Alasan |
|---|---|---|---|
| PWR_MGMT_1 (0x6B) | 0x80, lalu 0x01 | Reset, lalu clock dari PLL gyroscope | Clock PLL lebih stabil daripada osilator internal |
| SMPLRT_DIV (0x19) | 0x00 | Laju sampel 1 kHz | Lebih tinggi dari laju kendali 200 Hz sehingga data selalu baru |
| CONFIG (0x1A) | 0x03 | DLPF gyroscope 41 Hz | Meredam getaran motor dan berada di bawah frekuensi Nyquist 100 Hz untuk sampling 200 Hz |
| GYRO_CONFIG (0x1B) | 0x08 | Rentang 500 derajat/s, 65,5 LSB per derajat/s | Cukup untuk gerakan jatuh dengan resolusi yang baik |
| ACCEL_CONFIG (0x1C) | 0x08 | Rentang 4 g, 8192 LSB per g | Lonjakan percepatan saat roda menyentak tidak menyebabkan saturasi |
| ACCEL_CONFIG2 (0x1D) | 0x03 | DLPF accelerometer 41 Hz | Sama dengan gyroscope agar keduanya memiliki keterlambatan yang setara |

Empat belas byte data (accelerometer X, Y, Z, suhu, gyroscope X, Y, Z) dibaca dalam satu transaksi I2C mulai register 0x3B. Pada 400 kHz, transaksi ini memerlukan sekitar 18 byte x 9 bit / 400.000 bit/s = 0,4 ms, atau sekitar 8 persen dari periode kendali 5 ms. Jika pembacaan gagal 20 kali berturut turut (0,1 detik), motor dimatikan sebagai pengaman.

Bias gyroscope dikalibrasi saat boot dengan merata ratakan 600 sampel selama sekitar 1,5 detik ketika robot diam. Bias tersebut dikurangkan dari setiap pembacaan. Kalibrasi ulang dapat dilakukan dari HP.

### 5.3 Filtering: Complementary Filter

Sudut dari accelerometer dihitung dari arah gravitasi:

$$\theta_{acc} = \operatorname{atan2}(a_{depan},\ a_{atas})$$

Sudut ini tidak mengalami drift, tetapi sangat bising dan terganggu oleh percepatan translasi robot. Sebaliknya, integral laju gyroscope halus dalam jangka pendek, tetapi mengalami drift karena sisa bias ikut terintegrasi. Complementary filter menggabungkan keduanya:

$$\theta_k = \alpha\left(\theta_{k-1} + \omega_k\,\Delta t\right) + (1-\alpha)\,\theta_{acc,k}, \qquad \alpha = 0{,}99,\ \Delta t = 5\ \text{ms}$$

Konstanta waktu filter adalah

$$\tau = \frac{\alpha\,\Delta t}{1-\alpha} = \frac{0{,}99 \times 0{,}005}{0{,}01} \approx 0{,}5\ \text{s}$$

sehingga frekuensi silangnya $f_c = 1/(2\pi\tau) \approx 0{,}32$ Hz. Di bawah 0,32 Hz filter mempercayai accelerometer (mengoreksi drift), sedangkan di atas 0,32 Hz filter mempercayai gyroscope (meredam derau dan percepatan translasi). Nilai $\alpha$ yang tinggi dipilih karena MPU6500 dipasang sekitar 120 mm di atas sumbu roda, sehingga accelerometer menerima percepatan tangensial yang besar saat badan bergoyang.

Complementary filter dipilih dibanding Kalman filter karena hanya memerlukan satu perkalian dan satu penjumlahan per sampel, tidak membutuhkan model derau yang harus diidentifikasi, dan memberikan kinerja yang setara untuk estimasi satu sumbu dengan gyroscope berkualitas baik.

![Perbandingan estimasi sudut](assets/GrafikSimulasiFilter.png)

Simulasi di atas menggunakan getaran 0,12 g rms dan sisa bias gyroscope 0,5 derajat/s. Galat RMS estimasi sudut adalah 7,23 derajat untuk accelerometer saja, 8,98 derajat untuk integral gyroscope saja (terus bertambah karena drift), dan 1,40 derajat untuk complementary filter.

### 5.4 Algoritma Kendali: PID Kaskade

![Struktur kendali kaskade](assets/DiagramKendaliKaskade.png)

Sumber diagram: [`assets/drawio/DiagramKendaliKaskade.drawio`](assets/drawio/DiagramKendaliKaskade.drawio).

**Loop dalam: PID sudut (200 Hz).**

$$u = K_p\,e + K_i \int e\,dt + K_d\,\omega_{gyro}, \qquad e = \theta - \theta_{setpoint}$$

| Komponen | Implementasi | Alasan |
|---|---|---|
| Proporsional | $K_p\,e$ | Torsi koreksi sebanding kemiringan, melawan torsi gravitasi $m g l\,\theta$ |
| Integral | Dibatasi pada 300 satuan PWM (*anti-windup*) | Menghilangkan galat tunak akibat titik berat tidak simetris, tanpa menumpuk saat motor jenuh |
| Derivatif | Memakai laju gyroscope langsung (*derivative on measurement*) | Lebih halus daripada selisih sudut dan tidak menghasilkan lonjakan saat setpoint berubah |
| Saturasi keluaran | 1000 dari 1023 | Menyisakan waktu *off* PWM minimum bagi driver |

**Loop luar: PI kecepatan (40 Hz).** Robot yang hanya dijaga sudutnya tetap dapat melaju semakin cepat ke satu arah, karena sudut tegak dapat dipertahankan sambil terus berakselerasi. Loop luar menggeser setpoint sudut agar robot condong melawan arah lajunya hingga berhenti, dan sekaligus menjadi jalur perintah maju dari joystick.

$$\theta_{setpoint} = \theta_{offset} + \operatorname{sat}_{6^\circ}\!\left(K_{p,spd}\,e_v + K_{i,spd}\int e_v\,dt\right), \qquad e_v = v_{cmd} - \hat{v}$$

Robot tidak dilengkapi rotary encoder, sehingga kecepatan ditaksir dari keluaran PWM yang dilewatkan low-pass filter orde satu dengan konstanta waktu 0,1 detik:

$$\hat{v}_k = \hat{v}_{k-1} + \frac{\Delta t}{0{,}1}\left(\frac{u_k}{1000} - \hat{v}_{k-1}\right)$$

Pendekatan ini berlaku karena dalam kondisi tunak PWM rata rata sebanding dengan gaya gerak listrik balik motor, yang sebanding dengan kecepatan roda. Perintah joystick dilewatkan pembatas laju (*ramp*) 0,5 per detik agar setpoint tidak berubah mendadak.

**Belok.** Perintah belok ditambahkan secara diferensial: motor kiri menerima $u + u_{belok}$ dan motor kanan menerima $u - u_{belok}$. Karena keduanya sama besar dan berlawanan, komponen belok tidak mengubah torsi total yang menjaga keseimbangan.

### 5.5 Kompensasi Deadband Motor

Motor TT baru berputar setelah PWM melewati nilai tertentu karena gesekan statis gearbox. Hasil pengujian `PengujianMotor` menunjukkan motor kiri mulai berputar pada PWM 380 dan motor kanan pada PWM 480 (dari 1023). Firmware menetapkan `DEADBAND_L = 360` dan `DEADBAND_R = 460`, yaitu 20 di bawah titik mulai, lalu memetakan perintah sebagai berikut:

| Besar perintah $\lvert u \rvert$ | Duty yang dikirim | Alasan |
|---|---|---|
| kurang dari 1 | 0 | Motor mati, mencegah dengung |
| 1 sampai 10 | $\lvert u \rvert \times (D + 10)/10$ | Transisi halus di sekitar nol |
| 10 atau lebih | $D + \lvert u \rvert$, maksimum 1000 | Melompati zona mati sehingga koreksi kecil langsung menghasilkan torsi |

Tanpa kompensasi ini, koreksi untuk kemiringan kecil tidak menghasilkan gerakan roda, sehingga robot baru bereaksi setelah miring jauh dan berosilasi dengan amplitudo besar.

### 5.6 Mesin Status dan Pengaman

![Diagram mesin status](assets/DiagramMesinStatus.png)

Sumber diagram: [`assets/drawio/DiagramMesinStatus.drawio`](assets/drawio/DiagramMesinStatus.drawio).

| Status | LED biru ESP32 | Keterangan |
|---|---|---|
| STOP | mati | Motor tidak aktif |
| SIAP | berkedip lambat | Menunggu robot ditegakkan |
| SEIMBANG | menyala | Kendali aktif |
| JATUH | berkedip cepat | Motor dimatikan, menunggu ditegakkan |
| KALIBRASI | berkedip sangat cepat | Robot harus diam |

Robot hanya mulai menyeimbangkan diri setelah berada dalam 3 derajat dari setpoint selama 0,5 detik. Syarat ini mencegah motor menyentak saat robot masih rebah.

### 5.7 Remote Control Melalui HP

![Diagram komunikasi remote](assets/DiagramKomunikasiRemote.png)

Sumber diagram: [`assets/drawio/DiagramKomunikasiRemote.drawio`](assets/drawio/DiagramKomunikasiRemote.drawio).

| Fitur halaman | Fungsi |
|---|---|
| Status dan angka telemetri | Status robot, sudut, setpoint, PWM, dan laju loop aktual |
| Grafik | Sudut dan setpoint selama 15 detik terakhir |
| Joystick | Atas maju, bawah mundur, kiri dan kanan belok. Dilepas berarti robot diam di tempat |
| START dan STOP | Mengaktifkan dan mematikan kendali |
| Slider tuning | Mengubah Kp, Ki, Kd, setpoint, Kp speed, Ki speed, kecepatan maksimum, dan belok tanpa unggah ulang |
| Set tegak | Menjadikan sudut saat ini sebagai setpoint |
| Kalibrasi gyro, Simpan, Reset | Kalibrasi ulang, simpan parameter ke flash, kembali ke nilai awal |

Mode access point dipilih karena tidak bergantung pada jaringan arena pengujian. Protokol HTTP dengan permintaan berkala 100 ms dipilih karena dapat dijalankan pada browser HP mana pun tanpa aplikasi. Batas waktu 0,6 detik menjamin robot tidak terus melaju jika koneksi terputus.

### 5.8 Tuning Parameter dan Setpoint Sudut

| Parameter | Nilai awal firmware | Rekomendasi hasil simulasi | Nilai akhir hasil tuning |
|---|---|---|---|
| Kp sudut | 50 | 70 | 50 |
| Ki sudut | 100 | 100 | 100 |
| Kd sudut | 1,5 | 2,5 | 1,5 |
| Setpoint (`angleOffset`) | 0,0 derajat | sekitar 5 derajat condong ke depan (estimasi titik berat, Subbab 3.4) | 1,5 derajat |
| Kp speed | 20 | 25 | 20 |
| Ki speed | 5 | 5 | 5 |
| Kecepatan maksimum | 0,20 | 0,15 | 0,20 |
| Belok | 220 | 220 | 220 |

Prosedur tuning yang digunakan:

1. **Setpoint terlebih dahulu.** Pegang robot di titik seimbangnya (robot terasa ringan dan tidak cenderung jatuh ke depan maupun ke belakang), tekan STOP, Set tegak, lalu START. Setpoint yang salah menyebabkan robot terus condong dan melaju ke satu arah.
2. **Kp.** Untuk sementara atur Ki, Kp speed, dan Ki speed ke 0. Naikkan Kp hingga robot mampu berdiri beberapa detik sambil bergoyang.
3. **Kd.** Naikkan Kd bertahap 0,1 hingga goyangan besar dan lambat hilang. Jika motor berdengung atau bergetar cepat, Kd terlalu besar.
4. **Ki sudut.** Naikkan perlahan mulai 20 sampai 50 agar robot tidak condong ke satu sisi.
5. **Loop kecepatan.** Naikkan Kp speed hingga robot tidak lagi bergeser perlahan ke satu arah, lalu Ki speed agar robot kembali ke posisi semula.
6. **Kecepatan maksimum dan belok.** Atur saat robot dijalankan dengan joystick, lalu tekan Simpan.

<details>
<summary><b>Tabel gejala dan penyesuaian parameter</b></summary>

| Gejala | Kemungkinan penyebab | Penyesuaian |
|---|---|---|
| Langsung jatuh ke satu arah dan roda tidak mengejar | Arah motor atau tanda sudut terbalik | Ulangi KalibrasiIMU dan PengujianMotor |
| Lemas dan jatuh perlahan | Kp terlalu kecil | Naikkan Kp 10 |
| Goyangan besar dan lambat yang membesar | Kd terlalu kecil atau Ki terlalu besar | Naikkan Kd 0,1 sampai 0,2 atau turunkan Ki |
| Bergetar cepat dan motor berdengung | Kd atau Kp terlalu besar | Turunkan Kd, lalu Kp 5 sampai 10 |
| Berdiri, lalu perlahan melaju dan jatuh | Loop kecepatan lemah | Naikkan Kp speed 5 |
| Maju mundur bolak balik perlahan | Ki speed terlalu besar | Turunkan Ki speed |
| Selalu condong ke depan atau belakang | Setpoint salah | Set tegak, atau geser setpoint 0,1 |
| Roda baru bereaksi saat miring jauh | Deadband terlalu kecil | Ulangi PengujianMotor dan naikkan deadband |

</details>

---

## 6. Hasil Pengujian dan Data Eksperimen

### 6.1 Pengujian Modul (Kode pada Folder `test/`)

**Pengujian IMU** menggunakan [`test/KalibrasiIMU/KalibrasiIMU.ino`](test/KalibrasiIMU/KalibrasiIMU.ino). Perintah Serial Monitor (115200 baud, akhir baris Newline): `u` merekam posisi tegak dan bias gyroscope, `f` mendeteksi sumbu depan dan sumbu gyroscope ketika robot dicondongkan ke depan 20 sampai 30 derajat, `b` merekam sudut titik seimbang, dan `p` menyalakan atau mematikan keluaran Serial Plotter (acc, gyro, complementary).

| Pengujian | Hasil | Status |
|---|---|---|
| Register WHO_AM_I | diisi dari Serial Monitor (MPU6500 bernilai 0x70) | |
| Sumbu accelerometer arah depan | X, tanda positif (`ACC_FWD_AXIS = 0`) | Diterapkan di firmware |
| Sumbu accelerometer arah atas | Z, tanda positif (`ACC_UP_AXIS = 2`) | Diterapkan di firmware |
| Sumbu gyroscope poros roda | Y, tanda negatif (`GYRO_AXIS = 1`, `GYRO_SIGN = -1`) | Diterapkan di firmware |
| Bias gyroscope | diisi dari keluaran Serial Monitor | |
| Sudut titik seimbang (`angleOffset`) | diisi dari perintah `b` | |

**Pengujian motor** menggunakan [`test/PengujianMotor/PengujianMotor.ino`](test/PengujianMotor/PengujianMotor.ino) dengan roda diangkat. Perintah: `l`, `r`, `b` memilih motor kiri, kanan, atau keduanya; `+` dan `-` mengubah PWM sebesar 20; `f` dan `v` memilih arah maju atau mundur; `0` berhenti; `s` menjalankan sapuan PWM 0 sampai 1023 selama sekitar 20 detik.

| Pengujian | Motor kiri | Motor kanan | Tindak lanjut di firmware |
|---|---|---|---|
| Arah putar dengan perintah maju | maju | maju | `MOTOR_L_INVERT = false`, `MOTOR_R_INVERT = false` |
| PWM saat roda mulai berputar | 380 | 480 | `DEADBAND_L = 360`, `DEADBAND_R = 460` |
| Tegangan pin ENA dan ENB pada PWM 1023 | diisi (harus sekitar 3,3 V) | diisi (harus sekitar 3,3 V) | Membuktikan kabel masuk ke pin sinyal, bukan pin +5V |

Perbedaan deadband sebesar 100 satuan PWM antara kedua motor menunjukkan variasi gesekan gearbox antarunit motor TT. Tanpa kompensasi terpisah, robot akan cenderung berbelok ke sisi motor yang lebih ringan.

**Rangkaian uji breadboard.** Sebelum dipasang di chassis, seluruh modul diuji pada breadboard.

![Rangkaian breadboard](assets/RangkaianBreadboard.png)

Video pengujian breadboard: [assets/RangkaianBreadboard.mp4](assets/RangkaianBreadboard.mp4)

### 6.2 Hasil Simulasi Sebelum Uji Fisik

Sebelum pengujian fisik, algoritma pada `main.ino` disimulasikan pada model pendulum terbalik beroda yang memuat dinamika badan dan roda, model motor DC dengan karakteristik torsi terhadap kecepatan, jatuh tegangan L298N 2 V, gesekan gearbox setara deadband, DLPF 41 Hz, derau sensor, serta percepatan translasi yang terbaca accelerometer. Parameter massa dan titik berat diambil dari Subbab 3.4. Torsi henti motor menggunakan nilai tipikal motor TT 1:48 sebesar 0,8 kgf cm pada 6 V.

![Simulasi dorongan](assets/GrafikSimulasiDorongan.png)

![Simulasi maju](assets/GrafikSimulasiMaju.png)

| Skenario simulasi | Gain awal firmware | Gain rekomendasi |
|---|---|---|
| Berdiri diam 15 detik | Seimbang, RMS sudut 0,32 derajat | Seimbang, RMS sudut 0,61 derajat |
| Dorongan 0,15 N selama 0,1 detik | Seimbang, sudut maksimum 7,8 derajat | Seimbang, sudut maksimum 4,0 derajat |
| Dorongan 0,2 N selama 0,1 detik (grafik Skenario A) | Osilasi loop kecepatan membesar, jatuh pada t = 8,3 s | Seimbang, sudut maksimum 5,2 derajat |
| Dorongan 0,3 N selama 0,1 detik | Jatuh pada t = 4,7 s | Seimbang, sudut maksimum 6,8 derajat |
| Joystick maju penuh 5 detik, kecepatan maksimum 0,15 (grafik Skenario B) | Jatuh pada t = 7,1 s | Seimbang, menempuh 0,59 m, kecepatan puncak 0,26 m/s |
| Tanpa loop kecepatan (Kp speed dan Ki speed = 0) | Jatuh pada t = 2,3 s karena robot terus bergeser | |

Simulasi menunjukkan dua hal. Pertama, loop kecepatan mutlak diperlukan karena tanpa loop tersebut robot terus bergeser hingga jatuh. Kedua, dengan gain awal, loop kecepatan berinteraksi dengan PWM koreksi dari loop sudut. Taksiran kecepatan berasal dari PWM, sehingga PWM yang dikeluarkan untuk menegakkan badan ikut terbaca sebagai kecepatan. Kp sudut dan Kd yang lebih besar membuat loop dalam lebih cepat dan kaku, sehingga pemisahan waktu antara loop dalam dan loop luar lebih baik. Harga yang dibayar adalah RMS sudut saat diam sedikit lebih besar (0,61 derajat), yang masih jauh di bawah target 2 derajat. Hasil simulasi bukan data pengukuran, bergantung pada estimasi massa pada Subbab 3.4, dan hanya digunakan sebagai titik awal tuning.

### 6.3 Grafik Serial Plotter

Grafik diambil dari Serial Plotter Arduino IDE (115200 baud) dengan empat variabel: `sudut` (complementary filter), `setpoint`, `sudut_acc` (accelerometer saja), dan `pwm_div20` (keluaran PID dibagi 20 agar skalanya sebanding).

| Kondisi | Grafik |
|---|---|
| Robot seimbang diam | <img src="assets/SerialPlotterRobotDiam.jpeg" alt="Serial Plotter diam" width="250"> |
| Robot didorong pelan | <img src="assets/SerialPlotterRobotDidorong%20Pelan.jpeg" alt="Serial Plotter dorongan" width="250"> |
| Robot maju dengan controller | <img src="assets/SerialPlotterRobotMajuPakaiController.jpeg" alt="Serial Plotter maju" width="250"> |
| Robot maju dan belok | <img src="assets/SerialPlotterRobotMajuBelok.jpeg" alt="Serial Plotter maju belok" width="250"> |

### 6.4 Data Uji Bunker Challenge

Pengujian dilakukan pada Sabtu, 12 Desember 2026, di area Bunker A108.

### Data Pengujian Bunker Challenge

| Percobaan | Capaian | Jarak tempuh (m) | Waktu tempuh (s) | Kecepatan rata-rata (m/s) | Penyebab berhenti | Nilai lintasan |
|---|---|---|---|---|---|---|
| 1 | Belum Uji | Belum Uji | Belum Uji | Belum Uji | Belum Uji | Belum Uji |
| 2 | Belum Uji | Belum Uji | Belum Uji | Belum Uji | Belum Uji | Belum Uji |
| 3 | Belum Uji | Belum Uji | Belum Uji | Belum Uji | Belum Uji | Belum Uji |

### Data Uji Mandiri Sebelum Bunker Challenge

| Percobaan | Kondisi | Durasi berdiri (s) | Amplitudo osilasi (derajat) | Jarak maju (m) | Waktu (s) | Keterangan |
|---|---|---|---|---|---|---|
| 1 | Diam di lantai datar | 60 | 5 | - | - | Berdiri 60 detik |
| 2 | Diam, didorong ringan | 60 | 5 | - | - | Berdiri 60 detik |
| 3 | Maju dengan joystick | - | - | 2,40 | 48 | Rata-rata 0,05 m/s |
| 4 | Maju dan belok | - | - | 1,50 | 63 | Rata-rata 0,024 m/s |
---

## 7. Analisis Kendala dan Evaluasi

| No | Kendala | Analisis penyebab | Solusi yang diterapkan |
|---|---|---|---|
| 1 | Motor tidak berputar pada uji breadboard | Setelah jumper ENA dilepas, kabel D25 berisiko masuk ke pin +5V di sebelah pin ENA. Selain itu, jika jumper 5V-EN dilepas dan 5 V dari LM2596 tidak sampai, logika L298N tidak mendapat daya. | Jumper 5V-EN tetap terpasang, terminal 5V dikosongkan, dan pin ENA dan ENB diverifikasi dengan multimeter (0 V untuk sinyal, 5 V untuk pin +5V). |
| 2 | Deadband motor kiri dan kanan berbeda (380 dan 480) | Variasi gesekan gearbox antarunit motor TT | Deadband dikompensasi terpisah per motor. |
| 3 | Risiko ESP32 *reset* saat motor mulai berputar atau WiFi mengirim data | Lonjakan arus menurunkan tegangan sesaat di bawah ambang *brownout* | C1 470 µF di L298N, C2 100 sampai 470 µF di VIN ESP32, kabel daya 20 AWG. |
| 4 | Risiko error I2C saat motor aktif | Kopling gangguan dari kabel motor ke kabel I2C | Kabel motor dilewatkan pada jalur A dan B, kabel daya pada jalur D, dan kabel I2C tetap di PCB deck atas. DLPF 41 Hz dan pengaman motor mati setelah 0,1 detik tanpa data. |
| 5 | Pengukuran kecepatan tanpa encoder | Robot tidak dilengkapi rotary encoder | Kecepatan ditaksir dari low-pass PWM. Simulasi menunjukkan taksiran ini menimbulkan interaksi antara loop luar dan loop dalam, sehingga gain loop dalam dinaikkan. |
| 6 | Halaman remote berpotensi tidak terbuka di HP | HP dapat mengirim permintaan melalui data seluler karena WiFi robot tidak memiliki internet | Data seluler dimatikan dan HP diatur untuk tetap terhubung ke WiFi tanpa internet. |
| 7 | Titik berat tidak tepat di atas sumbu roda | Badan motor TT menghadap ke belakang sehingga titik berat bergeser sekitar 3,7 mm ke belakang (estimasi) | Setpoint dikalibrasi dengan tombol Set tegak dan dikoreksi oleh suku integral. |
| 8 | Torsi motor TT terbatas | Jatuh tegangan L298N sekitar 2 V mengurangi tegangan efektif motor | Massa berat diletakkan rendah, `maxSpeed` dibatasi, deadband dikompensasi. |

**Evaluasi.**

1. **Driver motor.** L298N menggunakan transistor bipolar dengan jatuh tegangan sekitar 2 V. Driver MOSFET seperti TB6612FNG akan memberikan tegangan motor sekitar 1,5 V lebih tinggi dan panas yang lebih kecil, sehingga ruang koreksi motor meningkat.
2. **Encoder.** Penambahan rotary encoder akan memberikan kecepatan roda aktual sehingga loop kecepatan tidak lagi bergantung pada taksiran PWM.
3. **Pemantauan baterai.** Pembagi tegangan ke pin ADC ESP32 dapat digunakan untuk memberi peringatan sebelum tegangan baterai menurunkan logika L298N.
4. **Kerapian kabel.** Kabel dilewatkan melalui jalur A, B, D, dan slot tengah yang tercetak pada chassis serta dikunci dengan klip, sehingga kabel daya, kabel motor, dan kabel sinyal tidak saling melilit.
5. **Massa motor di belakang.** Badan motor yang menghadap ke belakang menggeser titik berat. Pada revisi berikutnya, baterai depan dapat sedikit dimajukan agar titik berat berada tepat di atas sumbu roda dan setpoint mendekati nol.

---

## 8. Kesimpulan dan Video Demonstrasi

### 8.1 Kesimpulan

1. Self-Balancing Robot Kelompok 16 dirancang dengan chassis cetak 3D tiga tingkat berukuran lebar sekitar 190 mm dan tinggi sekitar 160 mm, sehingga memenuhi batas lebar 20 cm dan tinggi 30 cm. Motor dipasang di bawah base dan baterai di atas base, sehingga titik berat diperkirakan berada sekitar 44 mm di atas sumbu roda.
2. Estimasi sudut menggunakan complementary filter dengan $\alpha = 0{,}99$ pada 200 Hz. Dalam simulasi, galat RMS filter adalah 1,40 derajat, jauh lebih kecil daripada accelerometer saja (7,23 derajat) atau integral gyroscope saja (8,98 derajat).
3. Kendali kaskade PID sudut 200 Hz dan PI kecepatan 40 Hz, dengan kompensasi deadband per motor, dijalankan pada FreeRTOS task terpisah di core 1 sehingga periode sampling tidak terganggu WiFi.
4. Robot dapat dikendalikan dan di-tuning melalui HP menggunakan WiFi access point dan halaman web, dengan pengaman berhenti otomatis saat koneksi hilang lebih dari 0,6 detik.
5. Capaian akhir pada Bunker Challenge: **diisi setelah pengujian** (lihat Subbab 6.4).

### 8.2 Video Demonstrasi

| Video | Berkas |
|---|---|
| Teaser proyek | [assets/TeaserProyek.mp4](assets/TeaserProyek.mp4) |
| Pengujian rangkaian breadboard | [assets/RangkaianBreadboard.mp4](assets/RangkaianBreadboard.mp4) |
| Demonstrasi robot setelah dirakit | [assets/VideoDemo.mp4](assets/VideoDemo.mp4) |
| Tautan video demonstrasi daring | diisi tautan YouTube atau Google Drive |

---

## 9. Lampiran

### Lampiran A. Cara Mengunggah Program

1. Pasang Arduino IDE 2.
2. Buka *File*, *Preferences*, lalu isi *Additional boards manager URLs* dengan `https://espressif.github.io/arduino-esp32/package_esp32_index.json`.
3. Buka *Tools*, *Board*, *Boards Manager*, cari **esp32 by Espressif Systems**, lalu pasang (versi 2.x maupun 3.x dapat digunakan).
4. Pilih *Tools*, *Board*, **ESP32 Dev Module**, lalu pilih port USB ESP32.
5. Urutan unggah: `test/KalibrasiIMU`, kemudian `test/PengujianMotor` (roda diangkat), kemudian `src/main.ino`. Arduino IDE meminta berkas `.ino` berada di folder yang bernama sama. Untuk `src/main.ino`, terima tawaran Arduino IDE untuk membuat folder `main`, atau gunakan PlatformIO.
6. Jika unggah gagal dengan pesan "Connecting......", tahan tombol BOOT pada ESP32 saat pesan tersebut muncul.
7. Pengguna PlatformIO cukup membuka folder repository. Untuk mengunggah kode pengujian, ubah `src_dir` pada `platformio.ini` menjadi `test/KalibrasiIMU` atau `test/PengujianMotor`.

Penggunaan remote: matikan data seluler HP, sambungkan ke WiFi **SBR-Kelompok16** dengan sandi **12345678**, lalu buka **http://192.168.4.1**.

<details>
<summary><b>Perintah Serial Monitor firmware utama</b></summary>

| Perintah | Fungsi |
|---|---|
| `help` | Daftar perintah |
| `get` | Menampilkan semua parameter |
| `kp 55` (juga `ki`, `kd`, `off`, `kps`, `kis`, `spd`, `trn`) | Mengubah parameter |
| `save` dan `reset` | Menyimpan ke flash dan kembali ke nilai awal |
| `start` dan `stop` | Sama dengan tombol di HP |
| `trim` | Set tegak |
| `calib` | Kalibrasi gyroscope |
| `plot 0` dan `plot 1` | Mematikan dan menyalakan data Serial Plotter |

</details>

<details>
<summary><b>Troubleshooting</b></summary>

| Masalah | Pemeriksaan |
|---|---|
| WiFi robot tidak muncul | Periksa baris WiFi di Serial Monitor. Jika ESP32 terus *restart*, pasang C2 dan pastikan LM2596 tepat 5,0 V. |
| Halaman 192.168.4.1 tidak terbuka | Matikan data seluler, pilih tetap terhubung, ketik alamat lengkap dengan http. |
| Status TERPUTUS di HP | HP terlalu jauh atau berpindah ke jaringan lain. |
| WHO_AM_I bernilai 0xFF atau muncul I2C error | SDA dan SCL tertukar atau longgar, periksa VCC dan GND MPU. |
| Motor tidak bergerak sama sekali | Periksa jumper 5V-EN, GND bersama, saklar, dan LED L298N. |
| Satu motor tidak bergerak | Ukur pin ENA atau ENB pada PWM 1023. Nilai 0 V berarti kabel putus, 5 V berarti kabel masuk ke pin +5V. |
| Pin ENA benar tetapi tetap 0 V | GPIO mungkin rusak akibat pernah menerima 5 V. Pindahkan ke GPIO 18 atau 19 dan ubah `PIN_ENA` atau `PIN_ENB`. |
| Laju loop jauh di bawah 200 Hz | Error I2C berulang. Periksa kabel MPU dan jauhkan dari kabel motor. |
| Robot seimbang tetapi bergetar | Kd terlalu besar atau MPU tidak terpasang kaku. |

</details>

### Lampiran B. Simulasi Wiring di Wokwi

Folder [`assets/wokwi/`](assets/wokwi) berisi `diagram.json`, `sketch.ino` (salinan firmware), dan *custom chip* untuk komponen yang tidak tersedia di pustaka Wokwi (L298N, LM2596, BMS 2S, baterai 2S, motor TT, kapasitor). MPU6500 diwakili oleh MPU6050 karena memiliki pin dan peta register dasar yang sama.

1. Buka https://wokwi.com, lalu buat proyek baru dengan board ESP32.
2. Ganti isi `diagram.json` dan `sketch.ino` dengan berkas dari folder `assets/wokwi/`.
3. Tambahkan setiap pasangan berkas `nama.chip.json` dan `nama.chip.c` melalui menu tambah berkas (ikon plus pada tab berkas).
4. Rapikan posisi kabel bila perlu, lalu simpan tangkapan layar sebagai `assets/WiringWokwi.png`.

### Lampiran C. Halaman Laporan Interaktif

Berkas [`index.html`](index.html) menampilkan video teaser yang diputar otomatis, ringkasan spesifikasi, video demonstrasi, dan seluruh isi laporan ini. Halaman ini aktif melalui GitHub Pages: buka *Settings*, *Pages*, pilih *Deploy from a branch*, cabang `main`, folder `/ (root)`. Halaman akan tersedia pada alamat `https://deviputridev.github.io/FP-Embed-SelfBalancingRobot-Kelompok16/`.

GitHub tidak memutar video MP4 secara otomatis di dalam README, sedangkan animasi GIF diputar otomatis. Karena itu, bagian atas README menampilkan `TeaserProyek.gif` yang ditautkan ke `TeaserProyek.mp4`. Berkas GIF dapat dibuat dari video teaser menggunakan ffmpeg:

```bash
ffmpeg -i assets/TeaserProyek.mp4 -vf "fps=10,scale=640:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];[b][p]paletteuse" assets/TeaserProyek.gif
```

### Lampiran D. Sumber Diagram

Seluruh diagram pada laporan ini dibuat dengan draw.io dan sumbernya disimpan di folder [`assets/drawio/`](assets/drawio). Langkah memperbarui gambar diagram:

1. Buka https://app.diagrams.net, pilih *Open Existing Diagram*, lalu buka berkas `.drawio` yang diinginkan.
2. Ubah diagram bila perlu, lalu pilih *File*, *Export as*, *PNG*.
3. Atur *Zoom* 200 persen, centang *Border Width* 10, lalu simpan ke folder `assets/` dengan nama yang sama (contoh: `DiagramBlokSistem.drawio` menjadi `assets/DiagramBlokSistem.png`).

| Berkas sumber | Gambar hasil ekspor | Dipakai pada |
|---|---|---|
| `DiagramBlokSistem.drawio` | `DiagramBlokSistem.png` | Subbab 4.1 |
| `DiagramWiringLengkap.drawio` | `DiagramWiringLengkap.png` | Subbab 4.2 |
| `DiagramAlurDaya.drawio` | `DiagramAlurDaya.png` | Subbab 4.6 |
| `DiagramPenempatanKomponen.drawio` | `DiagramPenempatanKomponen.png` | Subbab 4.7 |
| `DiagramAlurProgram.drawio` | `DiagramAlurProgram.png` | Subbab 5.1 |
| `DiagramKendaliKaskade.drawio` | `DiagramKendaliKaskade.png` | Subbab 5.4 |
| `DiagramMesinStatus.drawio` | `DiagramMesinStatus.png` | Subbab 5.6 |
| `DiagramKomunikasiRemote.drawio` | `DiagramKomunikasiRemote.png` | Subbab 5.7 |

### Lampiran E. Referensi

1. InvenSense. *MPU-6500 Product Specification* dan *MPU-6500 Register Map and Descriptions*.
2. STMicroelectronics. *L298 Dual Full-Bridge Driver Datasheet*.
3. Texas Instruments. *LM2596 SIMPLE SWITCHER Power Converter Datasheet*.
4. Espressif Systems. *ESP32 Technical Reference Manual* dan dokumentasi Arduino-ESP32 (LEDC, WiFi, Preferences).
5. Grasser, F., D'Arrigo, A., Colombi, S., dan Rufer, A. C. (2002). JOE: A Mobile, Inverted Pendulum. *IEEE Transactions on Industrial Electronics*, 49(1), 107 sampai 114.
6. Colton, S. (2007). *The Balance Filter: A Simple Solution for Integrating Accelerometer and Gyroscope Measurements for a Balancing Platform*. MIT.
7. Ogata, K. (2010). *Modern Control Engineering* (edisi ke-5). Prentice Hall.
8. Modul Praktikum Sistem Tertanam 1 sampai 5 dan Guidebook Final Project EMBED 2026/2027.
