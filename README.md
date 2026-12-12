# Radict Sensor · XIAO ESP32-C3

โค้ดทั้งหมดอยู่ใน [RadictSensor.ino](RadictSensor/RadictSensor.ino) ไฟล์เดียว บอร์ดส่งเลขทดสอบผ่าน Bluetooth Low Energy (BLE) ประมาณทุก 1 วินาที โดยไม่ใช้ Wi-Fi หรือ Serial Monitor เลขนี้นับรอบการทำงานของบอร์ด ยังไม่มีการอ่านเซนเซอร์จริง

## อัปโหลดด้วย Arduino IDE

1. เปิด Arduino IDE 2 หากยังไม่มีบอร์ด ESP32 ให้เพิ่ม URL นี้ใน **Preferences → Additional Boards Manager URLs**

   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`

2. ติดตั้ง **esp32 by Espressif Systems** เวอร์ชัน `3.3.13` จาก **Boards Manager** ใช้ไลบรารี BLE ที่มากับแพ็กเกจได้เลย
3. เปิด `RadictSensor/RadictSensor.ino` เลือกบอร์ด **XIAO_ESP32C3** ต่อสาย USB-C ที่ส่งข้อมูลได้ แล้วเลือกพอร์ตของบอร์ด
4. กด **Verify** เพื่อตรวจโค้ด จากนั้นกด **Upload** เมื่อพร้อมเขียนทับเฟิร์มแวร์เดิม หลังอัปโหลด บอร์ดใช้เพียงแหล่งจ่ายไฟและเสาอากาศที่ต่อเข้ากับบอร์ด

## ทดสอบด้วยมือถือ

1. เปิด Bluetooth และอนุญาตสิทธิ์สแกนอุปกรณ์ให้แอป **nRF Connect for Mobile**
2. เปิดแอป กด **Scan** แล้ว **Connect** กับ **Radict Sensor** หากไม่เห็นชื่อ ให้ค้นหาจาก Service UUID ด้านล่าง
3. เปิด Service แล้วเลือก Characteristic ตามตาราง กด **Read** เพื่ออ่านค่าล่าสุด หรือเปิด **Notify** เพื่อรับค่าอัตโนมัติ เลือกแสดงผลแบบข้อความ UTF-8
4. ตรวจว่าเลขเพิ่มขึ้น เช่น `seq=12` → `seq=13` → `seq=14` จากนั้นปิด Notify แล้วลอง Read อีกครั้ง เลขต้องยังเพิ่มต่อ
5. ตัดการเชื่อมต่อ สแกนใหม่ แล้วเชื่อมต่อและเปิด Notify อีกครั้ง บอร์ดควรปรากฏใหม่และนับต่อจากเดิม

| รายการ | ค่า |
|---|---|
| ชื่ออุปกรณ์ | `Radict Sensor` |
| Service UUID | `ee0adee2-7ab4-4f26-b665-eede2ac74abf` |
| Characteristic UUID | `530971ee-c6da-4e29-bb89-deb791553b82` |
| คุณสมบัติ | Read, Notify |
| ข้อมูล | ข้อความ `seq=<เลขฐานสิบ>` ไม่มีอักขระขึ้นบรรทัดใหม่ ยาวสูงสุด 14 ไบต์ |

ตัวนับเริ่มที่ 0 ตอนบูตและวนกลับเป็น 0 หลัง 4294967295 บอร์ดนับต่อแม้ไม่มีมือถือเชื่อมต่อ หากเริ่ม BLE ไม่สำเร็จ บอร์ดจะรอ 5 วินาทีแล้วรีสตาร์ต รุ่นทดสอบนี้เปิดให้อุปกรณ์ใกล้เคียงอ่านเลขได้โดยไม่ต้องจับคู่ หลีกเลี่ยงการส่งข้อมูลส่วนตัวด้วยการตั้งค่านี้

## ตรวจ build ด้วย Arduino CLI

หลังติดตั้งแพ็กเกจบอร์ดแล้ว รันจากโฟลเดอร์หลักของโปรเจกต์

```sh
arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32C3 --warnings all --output-dir build/ble RadictSensor
```
