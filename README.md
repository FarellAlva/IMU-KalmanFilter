# IMU-KalmanFilter
GitHub :  https://github.com/FarellAlva/IMU-KalmanFilter
Task 1  : Implementasikan pada hardware menggunakan teknik kalman filter untuk mendapatkan output yang baik.
1. ESP32 + IMU sensor (MPU 6050 Akselerometer + Gyroscope)
2. Apply kalman filter
3. Lihat output nya dan bandingkan antara yang sudah di filter dan belum.

 
Dalam proyek ini, Kalman filter diimplementasikan untuk menciptakan output sudut Roll dan Pitch yang stabil dengan cara menggabungkan data dari dua sensor yang saling melengkapi. 
Giroskop bertindak sebagai pemberi prediksi awal yang mulus dan responsif, namun memiliki kelemahan yaitu datanya bisa drift seiring waktu. 
Untuk mengoreksinya, akselerometer digunakan sebagai "jangkar" pemasti yang akurat karena kemampuannya mendeteksi arah gravitasi, meskipun data mentahnya cukup noisy.

Kalman filter secara cerdas memadukan kedua sumber ini untuk mengambil kemulusan dari giroskop dan akurasi jangka panjang dari akselerometer (pitch dan roll. Yaw tidak bisa karena akselerometer tidak bisa digunakan sebagai pemasti, harus menggunakan sensor magnetometer).

