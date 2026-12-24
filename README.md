# Misi Keliling Arena: Robot 2WD Pembaca Warna

Simulasi robot dua roda yang berjalan sendiri di arena 3 x 3 m: melewati barisan bola, memotret dua kotak sambil tetap melaju, lalu kembali dan berhenti di area biru.

**Proyek 1 Ujian Tengah Semester, Arsitektur Sistem Robot Cerdas (RET502)**
Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic · Python · OpenCV

<!-- Setelah foto ada di docs/images/, hapus tanda komentar di baris berikut
![Tampilan simulasi](docs/images/01-arena.png)
-->

| Anggota | GitHub |
|---|---|
| Muhammad Rasyid Prasetyo | [mrasyiidp](https://github.com/mrasyiidp) |
| Muhammad Hazza | [MHazza330](https://github.com/MHazza330) |

---

## Daftar isi

1. [Apa yang dilakukan robot](#1-apa-yang-dilakukan-robot)
2. [Menjalankan dari nol](#2-menjalankan-dari-nol)
3. [Cara kerja, selangkah demi selangkah](#3-cara-kerja-selangkah-demi-selangkah)
4. [Isi folder](#4-isi-folder)
5. [Topik ROS 2](#5-topik-ros-2)
6. [Menguji tanpa Gazebo](#6-menguji-tanpa-gazebo)
7. [Jika ada masalah](#7-jika-ada-masalah)
8. [Dokumentasi](#8-dokumentasi)

---

## 1. Apa yang dilakukan robot

Robot bergerak **berlawanan arah jarum jam**, mulai dari area biru di kanan bawah.

| Urutan | Fase | Yang dilakukan | Yang dilihat kamera |
|---|---|---|---|
| 1 | `balls` | Melewati tiga bagian bola: **merah di kiri**, **hijau di kanan** | Bola merah dan hijau |
| 2 | `transit` | Melewati tikungan kiri bawah | Deteksi dimatikan |
| 3 | `capture` | Memotret kotak biru dan hijau **tanpa berhenti** | Kotak biru dan hijau |
| 4 | `finish` | Kembali ke area start lalu berhenti | Area biru |

Kamera hanya mencari warna yang sesuai dengan fasenya. Contohnya, saat fase `balls` warna biru diabaikan sehingga area start tidak mengganggu.

---

## 2. Menjalankan dari nol

Semua perintah diketik di terminal Ubuntu 24.04.

### Langkah 1: Pastikan ROS 2 Jazzy sudah terpasang

```bash
source /opt/ros/jazzy/setup.bash
ros2 pkg list | head
```

Jika muncul daftar paket, lanjutkan. Jika belum, pasang dulu dengan mengikuti [panduan resmi ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).

### Langkah 2: Pasang paket pendukung

```bash
sudo apt update
sudo apt install -y git python3-colcon-common-extensions python3-numpy python3-opencv wmctrl \
  ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-rviz2 ros-jazzy-rqt-image-view ros-jazzy-cv-bridge
```

### Langkah 3: Unduh repo ke folder `~/pj1`

```bash
git clone https://github.com/mrasyiidp/mid-sem-exam-project-1.git ~/pj1
```

Nama folder `~/pj1` penting karena dipakai oleh `jalankan_pj1.sh`.

### Langkah 4: Build

```bash
cd ~/pj1
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Build berhasil jika tiga paket selesai: `pj1_control`, `pj1_description`, `pj1_gazebo`.

### Langkah 5: Jalankan

```bash
ros2 launch pj1_gazebo sim.launch.py
```

Gazebo, RViz2, dan jendela kamera akan terbuka. Robot mulai bergerak beberapa detik setelah data odometri masuk.

Cara lain, dengan jendela yang otomatis disusun untuk layar 1920 x 1080:

```bash
bash ~/pj1/jalankan_pj1.sh
```

### Langkah 6: Pantau sampai selesai

Perhatikan pesan di terminal:

| Pesan | Artinya |
|---|---|
| `MULAI autonomous` | Robot mulai berjalan |
| `Menuju waypoint ... fase=...` | Titik tujuan dan fase saat ini |
| `Capture BIRU` / `Capture HIJAU` | Kotak dipotret |
| `SELESAI: robot berhenti di area biru start.` | Misi selesai |

Foto hasil capture tersimpan di `~/pj1_captures/`. Satu foto bergaris kotak deteksi, satu lagi polos (`_raw`).

### Pilihan saat menjalankan

| Argumen | Fungsi | Bawaan |
|---|---|---|
| `autonomous` | Robot berjalan sendiri | `true` |
| `rviz` | Membuka RViz2 | `true` |
| `camera_viewer` | Membuka jendela kamera mentah | `true` |

```bash
ros2 launch pj1_gazebo sim.launch.py autonomous:=false
```

Untuk melihat gambar kamera dengan hasil deteksi di jendela terpisah, buka terminal kedua:

```bash
cd ~/pj1 && source install/setup.bash
python3 camera_view.py
```

---

## 3. Cara kerja, selangkah demi selangkah

```mermaid
flowchart LR
    A["1. Peta rute"] --> B["2. Hitung posisi"]
    B --> C["3. Lihat warna"]
    C --> D["4. Koreksi rute"]
    D --> E["5. Gerakkan roda"]
    E --> B
```

### Langkah 1: Robot punya rute awal
`field_layout.py` menyimpan posisi start, deretan titik tujuan (*waypoint*), 10 bola merah, 10 bola hijau, dan 2 kotak. File ini juga dipakai untuk membuat arena Gazebo, jadi rute dan arena memakai data yang sama.

### Langkah 2: Robot menghitung posisinya
`encoder_odometry.py` mengubah putaran roda menjadi hitungan encoder (KY-040, 80 hitungan per putaran). Dari selisih roda kiri dan kanan didapat posisi dan arah robot. Arah tersebut dikoreksi sedikit demi sedikit dengan data IMU.

### Langkah 3: Kamera mencari warna
`vision_node.py` mengubah gambar ke ruang warna HSV, memilih warna sesuai fase, lalu menghitung jarak benda terhadap robot dari posisi pikselnya (`geometry.py`).

### Langkah 4: Rute digeser sesuai penglihatan
Kamera **tidak menyetir robot secara langsung**. `nav_core.py` bekerja seperti ini:

1. Posisi bola yang terlihat disimpan sebagai penanda, sehingga tetap diingat setelah keluar dari pandangan.
2. Jika pasangan merah dan hijau ditemukan, titik gerbang digeser ke tengah pasangan itu.
3. Jika hanya satu warna terlihat, titik digeser menyamping dengan koreksi yang lebih kecil.
4. Pergeseran dibatasi: 0,18 m untuk gerbang bola dan 0,15 m untuk area capture.

### Langkah 5: Robot mengikuti rute
`follower.py` membidik titik sedikit di depan robot pada jalur, lalu menentukan kecepatan maju dan belok. Kecepatan maksimum 0,18 m/s, dan dikurangi 25% di bagian bola. Jika arah melenceng jauh, robot berputar di tempat dulu.

### Langkah 6: Memotret sambil berjalan
Sebuah kotak dipotret setelah terlihat minimal 3 kali berturut-turut, pada jarak 0,55 sampai 0,80 m saat masih utuh, atau saat sudah lebih dekat dari 0,55 m. Robot tidak berhenti.

### Langkah 7: Berhenti di area biru
Pada fase `finish`, kamera mencari tepi jauh area biru untuk memperbaiki titik akhir. Robot berhenti saat mencapai titik tersebut.

### Pengaman
- Bola terlalu dekat di depan: robot mengurangi kecepatan dan menghindar.
- Robot tersangkut: robot mundur selama 1,2 detik.

---

## 4. Isi folder

```text
.
├── src/
│   ├── pj1_control/            # otak robot (Python)
│   │   └── pj1_control/
│   │       ├── field_layout.py      # data arena dan rute
│   │       ├── geometry.py          # hitungan kamera ke jarak
│   │       ├── encoder_odometry.py  # posisi robot
│   │       ├── vision_node.py       # deteksi warna dan capture
│   │       ├── nav_core.py          # koreksi rute
│   │       ├── follower.py          # pengikut jalur
│   │       └── navigator.py         # node ROS 2 pengendali
│   ├── pj1_description/        # bentuk robot: URDF, mesh, RViz
│   └── pj1_gazebo/             # arena, launch, alat bantu
├── camera_view.py              # penampil kamera
├── jalankan_pj1.sh             # jalankan dan susun jendela
└── LICENSE
```

### Spesifikasi robot di simulasi

| Bagian | Nilai |
|---|---|
| Penggerak | Diferensial 2 roda dengan 1 caster |
| Jari-jari roda | 0,034 m |
| Jarak antar roda | 0,149 m |
| Kamera (model C920) | 640 x 480, 20 Hz, sudut pandang 70° |
| IMU (GY-25) | 50 Hz |

---

## 5. Topik ROS 2

| Topik | Pengirim | Isi |
|---|---|---|
| `/camera/image_raw` | Gazebo (lewat bridge) | Gambar kamera |
| `/imu/data` | Gazebo (lewat bridge) | Data IMU |
| `/joint_states` | Gazebo (lewat bridge) | Putaran roda |
| `/odom`, `/odom_path` | `encoder_odometry` | Posisi dan jejak robot |
| `/encoder/ticks` | `encoder_odometry` | Hitungan encoder |
| `/vision/detections` | `vision_node` | Benda yang terlihat |
| `/camera/annotated` | `vision_node` | Gambar dengan label deteksi |
| `/capture/last`, `/capture/status` | `vision_node` | Hasil dan status capture |
| `/capture_markers` | `vision_node` | Penanda capture di RViz2 |
| `/nav/phase` | `navigator` | Fase misi |
| `/capture/request`, `/capture/targets` | `navigator` | Perintah dan perkiraan posisi kotak |
| `/plan` | `navigator` | Rute yang sudah dikoreksi |
| `/cmd_vel` | `navigator` | Perintah gerak |

---

## 6. Menguji tanpa Gazebo

`sim_check.py` menguji logika navigasi dengan robot dan kamera tiruan, termasuk kesalahan odometri dan posisi bola yang sedikit meleset.

```bash
cd ~/pj1/src/pj1_gazebo/tools
python3 sim_check.py --seed 1
```

Uji lulus jika robot selesai di dalam area biru, melakukan 2 capture, dan berjarak lebih dari 2 cm dari setiap bola. Uji ini tidak menggantikan uji di Gazebo.

Jika posisi bola atau kotak di `field_layout.py` diubah, buat ulang arena:

```bash
cd ~/pj1/src/pj1_gazebo
python3 tools/make_world.py
```

---

## 7. Jika ada masalah

| Gejala | Solusi |
|---|---|
| `Package 'pj1_gazebo' not found` | Jalankan `source ~/pj1/install/setup.bash` |
| Jendela kamera tidak muncul | Pasang `ros-jazzy-rqt-image-view` |
| Jendela tidak tersusun rapi | Pasang `wmctrl`. Di sesi Wayland, pilih "Ubuntu on Xorg" saat login |
| Robot diam | Pastikan `autonomous:=true` dan Gazebo tidak dalam keadaan jeda |
| Build bermasalah setelah folder dipindah | Hapus folder `build`, `install`, `log`, lalu build ulang |

---

## 8. Dokumentasi

<!-- Hapus tanda komentar setelah file fotonya diunggah.

### Arena dan posisi awal
![Arena](docs/images/01-arena.png)

### Desain robot
![Robot](docs/images/02-robot.png)

### Melewati bola
![Deteksi bola](docs/images/03-bola.png)

### Capture kotak biru dan hijau
| Biru | Hijau |
|---|---|
| ![Capture biru](docs/images/04-capture-biru.jpg) | ![Capture hijau](docs/images/05-capture-hijau.jpg) |

### Robot berhenti di finish
![Finish](docs/images/06-finish.png)

### Rute di RViz2
![RViz](docs/images/07-rviz.png)

### Node dan topik
![rqt_graph](docs/images/08-rqt-graph.png)

### Video
[Video satu putaran penuh](TEMPEL_LINK_VIDEO)
-->

---

Lisensi: [MIT](LICENSE)
