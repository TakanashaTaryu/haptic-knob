1. Deskripsi Tugas
Mahasiswa diminta merancang, merencanakan, dan mengembangkan sebuah sistem Haptic Knob yang dapat berinteraksi dengan lingkungan simulasi robotika menggunakan CoppeliaSim.

Haptic Knob merupakan perangkat interaksi manusia dan komputer yang memungkinkan pengguna memberikan input berupa gerakan rotasi sekaligus merasakan respons berupa gaya atau torsi dari sistem.

Sistem dirancang menggunakan motor DC 12 V, motor driver, magnetic encoder, dan mikrokontroler (Arduino Uno, ESP32, atau mikrokontroler sejenis).

Pada tugas ini, mahasiswa tidak hanya diminta merancang perangkat keras Haptic Knob, tetapi juga memahami bagaimana perangkat tersebut dapat berkomunikasi secara dua arah dengan CoppeliaSim.

2. Tujuan Tugas
Setelah menyelesaikan tugas ini, mahasiswa diharapkan mampu:

Membuat perencanaan desain mekanik dan elektronik Haptic Knob.

Memahami prinsip kerja motor DC sebagai aktuator pemberi umpan balik torsi.

Memanfaatkan magnetic encoder untuk membaca posisi dan arah putaran knob.

Mengintegrasikan mikrokontroler dengan CoppeliaSim.

Mengimplementasikan komunikasi data dua arah antara perangkat keras dan lingkungan simulasi.

Memahami konsep bidirectional communication dan closed-loop interaction antara manusia, perangkat keras, dan simulasi.

3. Ruang Lingkup dan Tahapan Pengerjaan
A. Perencanaan dan Desain Haptic Knob
Buatlah perencanaan desain Haptic Knob dengan memperhatikan aspek mekanik, elektronik, dan sistem kendali.

Komponen utama yang digunakan meliputi:

No.

Komponen

Fungsi

1

Mikrokontroler (Arduino/ESP32)

Pengolah data dan pengendali sistem

2

Motor DC 12 V (RS365)

Menghasilkan torsi pada knob

3

Motor Driver (TB6612/L298)

Mengendalikan motor DC

4

Magnetic Encoder

Membaca posisi dan arah putaran knob

5

Power Supply 12 VDC

Catu daya aktuator

Buatlah diagram blok sistem, skematik elektronik, serta rancangan mekanik Haptic Knob. Jelaskan fungsi setiap komponen dan prinsip kerja sistem yang dirancang.

B. Integrasi Haptic Knob dengan CoppeliaSim
Pelajari bagaimana Haptic Knob dapat diintegrasikan dengan CoppeliaSim melalui komunikasi data antara mikrokontroler dan komputer.

Terdapat dua arah komunikasi yang harus direncanakan:

1. Hardware → CoppeliaSim (Input)

Bagaimana Haptic Knob mengirimkan informasi ke CoppeliaSim?

Mahasiswa harus merencanakan mekanisme pengiriman data dari magnetic encoder ke lingkungan simulasi.

Contoh informasi yang dikirimkan:

Sudut rotasi knob.

Arah putaran knob.

Kecepatan rotasi knob.

Informasi tersebut selanjutnya digunakan untuk mengendalikan objek atau joint pada lingkungan simulasi CoppeliaSim.

2. CoppeliaSim → Hardware (Output)

Bagaimana CoppeliaSim memberikan informasi kembali kepada Haptic Knob?

Mahasiswa harus merencanakan mekanisme pengiriman data dari CoppeliaSim menuju mikrokontroler.

Contoh informasi yang dikirimkan:

Posisi objek atau joint pada simulasi.

Besarnya gaya atau torsi virtual.

Perintah untuk mengatur arah dan besar torsi motor DC.

Informasi tersebut akan diproses oleh mikrokontroler untuk mengendalikan motor DC sehingga pengguna dapat merasakan respons berupa gaya atau hambatan ketika memutar knob.

C. Perencanaan Arsitektur Komunikasi
Buatlah diagram komunikasi sistem yang menunjukkan hubungan antara:

Haptic Knob.

Mikrokontroler.

Komputer.

CoppeliaSim.

Tentukan protokol komunikasi yang akan digunakan, misalnya:

Serial Communication (USB/UART).

Wi-Fi (TCP/UDP).

ZeroMQ Remote API melalui Python sebagai penghubung antara CoppeliaSim dan mikrokontroler.

Jelaskan alasan pemilihan protokol komunikasi, format data yang dikirimkan, serta bagaimana proses pengiriman dan penerimaan data dilakukan.

4. Skenario Interaksi yang Harus Dirancang
Rancang sebuah skenario interaksi antara pengguna, Haptic Knob, dan CoppeliaSim.

Contoh skenario:

Pengguna memutar Haptic Knob searah jarum jam. Magnetic encoder membaca perubahan sudut putaran dan mengirimkan data tersebut ke CoppeliaSim. Objek atau joint pada simulasi kemudian bergerak mengikuti input dari Haptic Knob.

Ketika objek dalam simulasi menyentuh suatu permukaan atau mengalami hambatan, CoppeliaSim menghasilkan informasi gaya atau torsi virtual. Informasi tersebut dikirimkan kembali ke mikrokontroler untuk mengatur motor DC pada Haptic Knob.

Dengan demikian, pengguna dapat merasakan adanya hambatan ketika memutar knob.

5. Luaran Tugas
Setiap kelompok wajib mengumpulkan:

Dokumen perencanaan desain, meliputi desain mekanik, diagram blok, skematik elektronik, dan daftar komponen.

Diagram arsitektur komunikasi antara Haptic Knob, mikrokontroler, komputer, dan CoppeliaSim.

Flowchart algoritma untuk proses pembacaan encoder, pengiriman data, penerimaan data, dan pengendalian motor.

Rancangan skenario simulasi di CoppeliaSim.

Penjelasan protokol komunikasi yang digunakan, termasuk format data dan mekanisme komunikasi dua arah.

Video demonstrasi atau prototype, apabila implementasi perangkat keras dan simulasi telah berhasil dilakukan.

6. Pertanyaan Panduan
Dalam mengerjakan tugas ini, mahasiswa harus mampu menjawab pertanyaan berikut:

Bagaimana cara membaca sudut dan arah putaran Haptic Knob menggunakan magnetic encoder?

Bagaimana mengirimkan data posisi knob dari mikrokontroler ke CoppeliaSim?

Bagaimana CoppeliaSim dapat mengirimkan data posisi atau gaya virtual kembali ke mikrokontroler?

Bagaimana mikrokontroler mengubah informasi dari CoppeliaSim menjadi sinyal kendali motor DC?

Bagaimana memastikan komunikasi dua arah berjalan dengan baik dan memiliki respons yang cukup cepat?

Apa saja kendala yang mungkin terjadi pada sistem, khususnya terkait delay komunikasi, kestabilan sistem, dan respons torsi motor?


Arsitektur sistem yang disarankan
Haptic Knob


Catatan : 
Mahasiswa perlu memahami bahwa CoppeliaSim mengirimkan perintah atau nilai gaya/torsi virtual, sedangkan mikrokontroler menerjemahkannya menjadi PWM dan arah putaran motor melalui motor driver.

Untuk tahap awal, mahasiswa dapat menyelesaikan komunikasi posisi knob ke CoppeliaSim terlebih dahulu. Setelah berhasil, dilanjutkan dengan komunikasi arah sebaliknya untuk menghasilkan efek force feedback.