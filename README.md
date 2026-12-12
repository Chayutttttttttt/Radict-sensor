# Radict Sensor · XIAO ESP32-C3

เฟิร์มแวร์ Arduino C++ สำหรับทดสอบ USB Serial ของ Seeed Studio XIAO ESP32-C3 ส่งข้อความพร้อมเลขลำดับผ่าน USB-C ประมาณทุก 1 วินาที ใช้เฉพาะไลบรารีที่มากับ Arduino-ESP32 รุ่นนี้ยังไม่มีการอ่านเซนเซอร์หรือส่งข้อมูลผ่านเครือข่าย

## ใช้งานด้วย Arduino IDE

1. ติดตั้ง Arduino IDE 2 และเพิ่ม URL ด้านล่างใน **Preferences → Additional Boards Manager URLs** หากยังไม่มีแพ็กเกจ ESP32

   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`

2. เปิด **Boards Manager** แล้วติดตั้ง **esp32 by Espressif Systems** เวอร์ชัน `3.3.13` ที่ใช้ทดสอบ
3. เปิด [RadictSensor/RadictSensor.ino](RadictSensor/RadictSensor.ino) เลือกบอร์ด **XIAO_ESP32C3** และตั้ง **USB CDC On Boot → Enabled**
4. ต่อบอร์ดด้วยสาย USB-C ที่ส่งข้อมูลได้ เลือกพอร์ตของบอร์ด แล้วกด **Upload** เมื่อพร้อมเขียนทับเฟิร์มแวร์เดิม
5. เปิด **Serial Monitor** ที่ 115200 baud ควรเห็นข้อความลักษณะนี้

```text
Radict XIAO ESP32-C3 seq=0
Radict XIAO ESP32-C3 seq=1
Radict XIAO ESP32-C3 seq=2
```

เลขลำดับเริ่มที่ 0 ตอนบูตและวนกลับเป็น 0 หลัง 4294967295 บอร์ดนับทุกรอบที่พยายามส่งแม้ไม่ได้เปิด Serial Monitor จึงอาจเห็นเลขเริ่มต้นสูงกว่า 0 หรือข้ามบางเลขเมื่อเปิดพอร์ตใหม่

ถ้าไม่พบพอร์ต ให้ลองเปลี่ยนสาย USB หรือกด BOOT ค้างไว้ขณะเสียบสายแล้วปล่อย จากนั้นเลือกพอร์ตและอัปโหลดอีกครั้ง หากบอร์ดยังอยู่ในโหมดดาวน์โหลดหลังอัปโหลด ให้กด RESET หนึ่งครั้ง

## ใช้งานด้วย Arduino CLI

รันจากโฟลเดอร์หลักของโปรเจกต์ ติดตั้งแพ็กเกจบอร์ดครั้งแรกด้วยคำสั่งเหล่านี้

```sh
arduino-cli core update-index --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core install esp32:esp32@3.3.13 --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
```

ตรวจ build โดยไม่ต้องต่อบอร์ดได้ด้วยคำสั่งนี้

```sh
arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32C3 --warnings all --output-dir build RadictSensor
```

เมื่อต่อบอร์ดแล้ว ตรวจพอร์ตด้วย `arduino-cli board list` แทนที่ `/dev/ttyACM0` ด้วยพอร์ตที่พบ เช่น `COM5` บน Windows

```sh
arduino-cli upload --fqbn esp32:esp32:XIAO_ESP32C3 --port /dev/ttyACM0 --input-dir build RadictSensor
arduino-cli monitor --port /dev/ttyACM0 --config baudrate=115200
```

## ทดสอบบนคอมพิวเตอร์

[tests/heartbeat.cpp](tests/heartbeat.cpp) จำลอง Serial และเวลาเพื่อทดสอบโค้ดในสเก็ตช์โดยตรง ครอบคลุมข้อความและ CRLF การเขียนล้มเหลว การวนเลขลำดับและเวลา รวมถึงกรณีที่การส่งใช้เวลานานกว่าหนึ่งรอบ

```sh
mkdir -p build
g++ -std=c++17 -Wall -Wextra -Werror -pedantic tests/heartbeat.cpp -o build/heartbeat
./build/heartbeat
```

โปรแกรมทดสอบจะจบด้วยรหัส 0 เมื่อผ่านทุกกรณี การยืนยันพอร์ต USB และระยะเวลาส่งจริงต้องใช้บอร์ด
