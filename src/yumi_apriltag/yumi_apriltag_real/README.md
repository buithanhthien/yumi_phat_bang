# yumi_apriltag_real

Docking lùi theo AprilTag cho robot Yumi **thật**: camera RealSense D435i ở mặt sau xe, tag dán trên tường.
Gói mô phỏng `yumi_apriltag_sim` dùng lại đúng code ở đây, nên cái chạy trong Gazebo cũng là cái chạy trên xe.

Đang dùng tờ giấy có hai tag 36h11 **ID 6** (trái) và **ID 7** (phải), viền đen 49,4 mm, xe lùi vào **chính giữa hai tag**.

> **Đã dock được trên robot thật** ngày 26 và 28/12/2026, đuôi dừng cách tường 18,0 tới 21,0 cm.
> Bảy bước dưới đây là để làm lần đầu, hoặc làm lại sau khi tháo camera hay dán lại tag.
> **Dùng hằng ngày** thì không cần lệnh nào ở đây: mở `robot_ui`, bấm **Docking**. Xem mục Docking trong `robot_ui/README.md`.

## Nhìn nhanh

Chỉ **một file phải sửa**: `config/measured.yaml`. Sửa xong chạy lại launch là được, không phải build lại.

```
bạn đo bằng thước ──> measured.yaml ─┬─> camera nằm đâu trên xe, tag to bao nhiêu ──> camera.launch.py
                                     └─> tag dán đâu trên map, xe to bao nhiêu ────> docking_real.launch.py
```

| Lệnh | Để làm gì | Xe có tự chạy không |
|---|---|---|
| `ros2 launch yumi_apriltag_real camera.launch.py` | mở camera, nhận diện tag, cửa sổ xem | không |
| `ros2 run yumi_apriltag_real measure` | đo tag 30 lần, in số trung bình | không |
| `ros2 run yumi_apriltag_real depth_check` | xem độ sâu của camera đang thấy gì sau xe, camera có bị chúc không | không |
| `ros2 launch yumi_apriltag_real docking_real.launch.py` | robot, AMCL, Nav2, camera, cửa sổ docking, khi không mở `robot_ui` | có, khi bấm DOCK |
| `ros2 launch yumi_apriltag_real window.launch.py` | mở lại cửa sổ docking nếu lỡ đóng, hoặc mở trên laptop | có, khi bấm DOCK |

Mọi terminal đều chạy trên máy của robot (trừ mục Làm việc qua SSH) và bắt đầu bằng:

```bash
source ~/yumi_phat_bang/setup_yumi.bash
unset ROS_DOMAIN_ID        # robot thật ở domain 0; mô phỏng dùng 80
```

## Bước 1. Cài đặt (một lần, trên máy của robot)

**1a. Chép code từ laptop sang mini PC.** Chạy trên **laptop**, thay `TEN@DIA_CHI` bằng tên đăng nhập và IP của mini PC:

```bash
rsync -av --exclude __pycache__ ~/yumi_phat_bang/src/yumi_apriltag/yumi_apriltag_real \
      TEN@DIA_CHI:yumi_phat_bang/src/yumi_apriltag/
```

Không có mạng chung thì chép thư mục `yumi_apriltag_real` qua USB vào đúng chỗ đó. Chỉ chép `src`, không chép `build` và
`install`. Không cần chép `yumi_apriltag_sim`.

**1b. Cài thư viện và build.** Từ đây trở đi đều chạy trên **mini PC**:

```bash
sudo apt update
sudo apt install ros-jazzy-realsense2-camera ros-jazzy-apriltag-ros ros-jazzy-image-proc python3-opencv
cd ~/yumi_phat_bang
colcon build --symlink-install --packages-select yumi_apriltag_real
source setup_yumi.bash
```

**1c. Cài quyền USB cho RealSense.** Gói apt không kèm phần này. Rút camera ra trước, làm xong cắm lại vào cổng USB 3:

```bash
wget https://raw.githubusercontent.com/IntelRealSense/librealsense/master/config/99-realsense-libusb.rules
sudo cp 99-realsense-libusb.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

**1d. Kiểm tra camera, chưa cần robot.** Mở `ros2 launch yumi_apriltag_real camera.launch.py`, giơ tờ giấy trước camera:

| Kiểm tra | Lệnh | Đạt khi |
|---|---|---|
| nhận ra hai tag | nhìn cửa sổ | dải xanh THẤY TAG, hai khung xanh quanh tag |
| đủ nhanh | `ros2 topic hz /detections` | gần 30 Hz (laptop đo được 29,98) |
| đúng cổng USB 3 | `lsusb -t` | dòng của camera ghi `5000M` hoặc cao hơn |
| mini PC đủ sức | `top` | `component_conta` khoảng 65% một nhân trên laptop; mini PC yếu hơn thì cao hơn |

Chậm hơn 15 Hz mà CPU đã đầy thì thêm `color_profile:=640x480x15`.

Mini PC không gắn màn hình thì vào bằng `ssh -XC TEN@DIA_CHI`: chương trình chạy trên mini PC, cửa sổ hiện trên laptop.
Từ bước 5 (xe có động cơ) thì **không** dùng cách này, xem [Làm việc qua SSH](#làm-việc-qua-ssh).

## Làm việc qua SSH

Dùng khi mini PC không gắn màn hình. Gốc của cách làm: **mọi thứ điều khiển xe chạy trên mini PC, laptop chỉ mở cửa sổ và RViz**.
Hai máy nói chuyện bằng ROS qua mạng, nên rớt Wi-Fi thì lệnh lái tay ngừng ngay.

```
laptop                                   mini PC (tmux, không cửa sổ)
cửa sổ docking, RViz  <─── Wi-Fi ───>    camera, tag, Nav2, dock_node, velocity_arbiter -> động cơ
```

**Trên mini PC** (vào bằng `ssh TEN@DIA_CHI`). `tmux` giữ chương trình chạy tiếp khi SSH bị ngắt:

```bash
sudo apt install tmux                       # một lần
tmux new -s yumi
cd ~/yumi_phat_bang && source setup_yumi.bash && unset ROS_DOMAIN_ID
export ROS_STATIC_PEERS=IP_LAPTOP
ros2 launch yumi_apriltag_real docking_real.launch.py gui:=false rviz:=false
```

Rời ra mà chương trình vẫn chạy: `Ctrl+B` rồi `D`. Vào lại: `tmux attach -t yumi`. Tắt hẳn: vào lại rồi `Ctrl+C`.

**Trên laptop:**

```bash
cd ~/yumi_phat_bang && source setup_yumi.bash && unset ROS_DOMAIN_ID
export ROS_STATIC_PEERS=IP_MINI_PC
ros2 launch yumi_apriltag_real window.launch.py with_rviz:=true
```

Xem IP của mỗi máy bằng `hostname -I`. Mini PC có nhiều địa chỉ (còn mạng STM32, lidar, docker): lấy địa chỉ cùng dải với laptop,
ví dụ hai máy đều là `192.168.1.x`. Phải khai ở **cả hai** máy: khai một bên thì chỉ thấy khoảng 32 chương trình đầu tiên.
`setup_yumi.bash` giới hạn ROS trong một máy để không lẫn với robot khác cùng mạng; `ROS_STATIC_PEERS` chỉ mở thêm đúng một địa chỉ.
Gõ `ros2 topic list` mà không thấy topic của máy kia thì chạy `ros2 daemon stop` rồi gõ lại.

**Ba điều cần nhớ:**

1. **Chỉ sửa `measured.yaml` trên laptop**, sửa xong chạy lại lệnh `rsync` ở bước 1a rồi mở lại launch ở cả hai máy. Hai máy phải
   có cùng số đo, vì cửa sổ đọc file của laptop còn `dock_node` đọc file của mini PC.
2. Lệnh `measure` chạy trên **mini PC**.
3. Đang tự lùi vào dock mà rớt Wi-Fi thì xe **vẫn lùi tiếp cho xong**, vì phần đó chạy hết trên mini PC. Lúc ấy nút HỦY trên laptop
   không tới được xe, nên luôn cầm sẵn tay cầm PS2 hoặc nút dừng khẩn.

Vì sao không lái qua `ssh -XC`? Khi đó cửa sổ chạy trên mini PC, còn phím bấm đi từ laptop sang. Rớt mạng lúc đang giữ W thì
mini PC không biết bạn đã nhả phím. Đo trong mạng giả lập, cắt mạng khi đang giữ W (`velocity_arbiter` dừng xe 0,5 s sau lệnh cuối):

| Cửa sổ chạy ở đâu | Lệnh W còn gửi thêm |
|---|---|
| laptop, nối bằng `ROS_STATIC_PEERS` | 0,13 s |
| mini PC, xem qua `ssh -XC` | 0,97 s |

## Bước 2. Gắn camera, dán tag, điền số ban đầu

Gắn camera trước, dán tag sau, vì độ cao của tag phụ thuộc camera.

1. Gắn camera ở giữa mặt sau, lỗ vít chân máy ở **dưới**, mặt kính song song với mặt sau xe. Kiểm tra bằng thước thủy.
2. Đo $h$: từ **mặt dưới xe** thẳng lên tâm mắt kính, để tính `camera.z`. Đo thêm $H_{cam}$: từ sàn nhà tới tâm mắt
   kính, để biết dán tag cao bao nhiêu.
3. Dán tag phẳng, thẳng đứng, đúng chiều, tâm tag cao bằng $H_{cam}$. Giữ nguyên viền trắng.
4. Điền `config/measured.yaml`:

| Số | Cách tính |
|---|---|
| `camera.x` | $-(0{,}500 + \text{phần mặt kính nhô ra khỏi mặt sau}) + 0{,}004$. Kính thụt vào thì phần nhô là số âm |
| `camera.y` | $-0{,}0175$ nếu tâm thân camera nằm đúng giữa xe. Lệch sang trái xe thì cộng, sang phải thì trừ |
| `camera.z` | $-0{,}125 + h$, với $h$ đo từ **mặt dưới xe** thẳng lên tâm mắt kính (đang dùng $h = 0{,}065$). Số $-0{,}125$ là độ cao mặt dưới xe so với `base_link` theo bản vẽ |
| `tag.black_edge` | cạnh **viền đen** đo trên tờ đã in, không tính viền trắng. Tờ đang dùng: 0,0494 |
| `tag.places` | mỗi tag một dòng `ID: x`, với $x$ là tâm tag cách **điểm lùi vào** bao nhiêu mét, đứng nhìn vào tờ giấy thì trái âm, phải dương |
| `robot.half_width` | từ giữa xe ra điểm xa nhất bên hông, **tính cả bánh xe** |
| `tag.map_x`, `map_y`, `map_yaw` | để trống cũng dock được, chỉ cần khi muốn có dòng Chuẩn (bước 7) |

Chọn điểm lùi vào bằng `tag.places`. Hai tâm tag cách nhau 85,2 mm (tính từ ảnh camera thật, viền đen 49,4 mm):

| Muốn đuôi xe lùi vào | Ghi |
|---|---|
| chính giữa hai tag (đang dùng) | `6: -0.0426` và `7: 0.0426` |
| đúng tag 6 | `6: 0.0` và `7: 0.0852` |
| đúng tag 7 | `6: -0.0852` và `7: 0.0` |
| chỉ có một tag 6 | chỉ để dòng `6: 0.0` |

Cắt rời hai tag rồi dán lại thì đo lại khoảng cách tâm. Khai sai quá 2 mm, terminal sẽ báo số đo được.

## Bước 3. Xem camera có đọc đúng khoảng cách không

Chưa bật động cơ, xe đẩy bằng tay. Cắm camera vào cổng USB 3, tắt chương trình camera khác nếu đang mở (camera chỉ cho một
chương trình dùng).

```bash
ros2 launch yumi_apriltag_real camera.launch.py
```

Cửa sổ hiện ảnh và dải màu THẤY TAG hoặc MẤT TAG kèm lý do. Đặt xe thẳng trước tag rồi mở terminal thứ hai:

```bash
ros2 run yumi_apriltag_real measure
```

So số `z` ở dòng "Từ camera tới tag" với thước đo từ mặt kính tới tường, ở ba chỗ 0,5 m, 1,0 m và 1,5 m:

| Kết quả | Nghĩa là |
|---|---|
| Lệch không quá 2 cm ở 1 m | đạt, sang bước 4. Lúc dock xong tag chỉ cách 0,2 m nên sai số nhỏ hơn nhiều |
| Sai cùng một **tỉ lệ** ở cả ba chỗ | `tag.black_edge` khai sai |
| Lệch cùng một **số cm** ở cả ba chỗ | thước bắt đầu đo từ sai điểm |

Tiêu cự và độ méo ống kính không phải khai: camera tự gửi, launch tự nắn ảnh trước khi nhận diện.

## Bước 4. Chỉnh vị trí camera trên xe

Kẻ trên sàn một đường vuông góc với tường, đi qua ngay dưới tâm tag. Đặt giữa đuôi xe lên đường đó, hai góc đuôi
cách tường **bằng nhau**. Gọi $d$ là khoảng cách từ mặt sau xe tới tường. Làm ở hai chỗ: A xa ($d_A \approx 1{,}5$ m)
và B gần ($d_B \approx 0{,}5$ m), mỗi chỗ chạy `measure` một lần và ghi dòng "Từ base_link tới tag".

```
Nhìn từ trên                                         tường
   ┌───────────────┐                                   │
   │               │ góc đuôi  ←───── bằng nhau ──────→│
   │   base_link  [camera] ─ ─ ─ đường kẻ ─ ─ ─ ─ ─ ─ [tag]
   │               │ góc đuôi  ←───── bằng nhau ──────→│
   └───────────────┘                                   │
           ├─0,5 m─┤←────────────── d ───────────────→│

Nhìn ngang                                           tường
   ────base_link───┐  mặt sàn xe, cao 0,159 m          │
                   │     z của camera là số âm         │
                [camera] ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ [tag]
                 H_cam                               H_tag
   ═════════════════════ sàn nhà ══════════════════════╧═
```

Nếu sáu số của camera đúng hết thì phải đọc được:

$$x = -(0{,}500 + d), \qquad y = 0, \qquad z = H_{tag} - H_{\text{sàn xe}}$$

**4a. Chỉnh góc trước.** Camera lệch góc thì sai số lớn dần theo khoảng cách, nên so A với B:

$$\text{yaw mới} = \text{yaw} + \frac{y_A - y_B}{d_A - d_B}, \qquad \text{pitch mới} = \text{pitch} + \frac{z_A - z_B}{d_A - d_B}$$

Kết quả tính bằng rad. Phần cộng thêm nhỏ hơn 0,01 (khoảng $0{,}5^\circ$) thì bỏ qua, vì đặt xe bằng tay cũng sai cỡ đó.

**4b. Chỉnh vị trí sau.** Lưu góc mới, chạy lại `camera.launch.py`, đo lại ở B. Phần sai còn lại không đổi theo
khoảng cách nên cộng thẳng:

$$x\ \text{mới} = x + (x_{\text{đúng}} - x_{\text{đọc}}), \quad \text{làm tương tự với } y \text{ và } z$$

**4c. Kiểm tra.** Lưu đủ sáu số, chạy lại launch, đặt xe ở $d = 1{,}0$ m. Mỗi trục lệch dưới 2 cm là đạt.

**4d. Kiểm tra độ sâu.** Độ sâu dùng để thấy vật thấp trên đường lùi (mũi giày, hộp), xem mục
[Chờ vật cản](#chờ-vật-cản). Giữ `camera.launch.py` đang chạy, xe đứng yên cách tường 1,0 m, sàn sau xe trống, rồi mở terminal thứ hai:

```bash
ros2 run yumi_apriltag_real depth_check
```

```
15 ảnh/s | không đo được  6% | sàn cao +0.3 cm, camera chúc 0.8°, nghiêng -0.2° (khai đúng là pitch: 0.014, roll: -0.003) | vật gần nhất: cách đuôi 1.00 m, ...
```

| Làm gì | Phải thấy | Nếu khác |
|---|---|---|
| sàn trống | vật gần nhất chính là tường, đúng khoảng cách đo bằng thước | sàn bị nhận nhầm là vật: sửa `pitch`, `roll` theo dòng in ra, hoặc tăng `depth.clear` |
| đặt hộp cao 8 tới 10 cm cách đuôi 0,4 m | vật gần nhất: cách đuôi 0,40 m, đúng bên | xem lại `camera.x`, `camera.y` |
| đẩy xe lại gần tường 0,2 m | "không đo được" vẫn dưới 30% | cao hơn thì tăng `depth.max_missing`, để xe không tưởng camera bị che |
| `ros2 topic hz /detections` | vẫn gần 30 Hz như khi `depth:=false` | tụt nhiều thì máy hoặc cổng USB không đủ sức: đặt `depth.use: false` và báo lại |

Camera chúc hoặc ngóc quá 1,5° thì phải sửa: 3° đã đủ làm một mũi giày cách 1 m trông như nằm sát sàn.

## Bước 5. Mở cửa sổ docking và lưu pre-dock

Từ bước này xe có động cơ. Để sẵn tay cầm PS2 hoặc nút dừng khẩn.

```bash
ros2 launch yumi_apriltag_real docking_real.launch.py
```

Đang mở `robot_ui` thì bấm tab **Docking** trong đó, không cần lệnh này. Đã lỡ bấm **Bật Nav2 và RViz** trong `robot_ui` rồi mới
chạy lệnh trên cũng được: launch tự nhận ra, chỉ mở thêm camera, docking và cửa sổ. Map trong `robot_ui` phải đúng là map lúc
lưu pre-dock (đang dùng `X5_19102026`). Mini PC đã tự chạy micro-ROS agent khi bật máy thì launch tự nhận ra và không mở
agent thứ hai. Cửa sổ giống hệt bên mô phỏng:

| Trên cửa sổ | Để làm gì |
|---|---|
| nút **DOCK** | bắt đầu docking từ pre-dock đang chọn. Đang chạy thì nó đổi thành **HỦY** |
| đèn xanh, vàng, nâu | đã dock, chưa dock, không dock được. Dòng chữ bên cạnh ghi đang làm gì và đang ở lần thử thứ mấy |
| ô **Pre-dock** | chọn chỗ xe đứng trước khi lùi vào |
| **Lưu chỗ xe đang đứng**, **Xóa** | thêm hoặc bỏ một pre-dock. Danh sách nằm trong `config/predock_saved.yaml` |
| W A S D | giữ để lái, nhả là dừng. Khóa trong lúc docking |

1. Trong RViz bấm **2D Pose Estimate** đặt xe đúng chỗ, lái một đoạn cho lidar khớp với tường trên map. Chưa khớp mà lưu thì
   pre-dock sẽ sai chỗ.
2. Lái tới trước tag: đuôi hướng vào tag, cách tường khoảng 1,0 m, lệch dưới 5 cm, xoay dưới 5°. Số đọc ngay trên cửa sổ.
3. Bấm **Lưu chỗ xe đang đứng**. Danh sách có thêm `P1`, nút DOCK sáng lên.

## Bước 6. Dock lần đầu, chưa cho Nav2 chạy

1. Tạm sửa `max_attempts: 1` trong `config/docking.yaml` rồi mở lại launch: hỏng là dừng luôn, xe không tự quay lại bằng Nav2.
2. Xe vẫn đứng ở `P1` vừa lưu, bấm **DOCK**. Xe đang đứng đúng chỗ đó nên bỏ qua Nav2, nhìn tag và lùi luôn.
3. Xe phải dừng khi đuôi cách tường 20 cm, đèn xanh lá sáng. Đo lại bằng thước.
4. Muốn dừng giữa chừng: nút **HỦY**, `Space`, `Esc`, hoặc đẩy cần PS2 (PS2 được ưu tiên hơn docking).
   Nút **DỪNG** của `robot_ui` cũng dừng được, kể cả lúc xe đang lùi.

Làm lại vài lần, lần sau đứng lệch 5 tới 10 cm. Ổn rồi thì trả `max_attempts` về 10.

## Bước 7. Chạy đủ

Lái xe ra xa, chọn `P1`, bấm **DOCK**: Nav2 đưa xe tới `P1` rồi xe tự lùi vào. Lần 1 hỏng thì từ lần 2 xe tự lùi từ chỗ
thẳng tag, vì lúc đó camera đã đo được tag nằm đâu trên map.

**Muốn có thêm dòng Chuẩn trong ô Pre-dock** (chỗ thẳng tag, cách tường đúng 1,0 m, tự tính): cho xe đứng yên trước tag, chạy
`ros2 run yumi_apriltag_real measure`, dán ba dòng cuối vào mục `tag` của `measured.yaml` rồi mở lại launch:

```yaml
  map_x: -0.6012
  map_y: 2.1338
  map_yaw: -1.5702
```

Số này chỉ để Nav2 biết đưa xe tới đâu, nên sai vài cm không sao. Đường lùi luôn tính theo camera.

## Khi không được

| Thấy gì | Vì sao | Làm gì |
|---|---|---|
| "ĐANG CHỜ CAMERA", log ghi `No RealSense devices were found` | máy không thấy camera, hoặc thiếu quyền USB | cắm lại vào cổng USB 3; vẫn vậy thì làm bước 1c |
| log ghi `Device or resource busy` | chương trình khác đang giữ camera | tắt nó, ví dụ `d435i_apriltag.launch.py` hoặc `realsense-viewer` |
| có ảnh nhưng MẤT TAG | ảnh lóa, mất viền trắng, sai tag, đứng quá xa | phải là tag 36h11 có ID ghi trong `tag.places`, còn viền trắng, không bị đèn rọi thẳng |
| cần thấy tag từ xa hơn | tag 49,4 mm nhỏ dần theo khoảng cách | thêm `color_profile:=1280x720x30` (tag to gấp rưỡi trên ảnh, tốn CPU hơn), hoặc in tag to hơn |
| "tâm cách nhau đo được ... mm" | `tag.places` khác tờ giấy thật | đo lại bằng thước rồi sửa `tag.places` |
| launch dừng ngay, báo `measured.yaml: ... cần một con số` | file số đo thiếu hoặc gõ nhầm số đó | điền lại đúng dòng nó nêu |
| nút DOCK mờ, ô Pre-dock ghi "Chưa có" | chưa lưu pre-dock nào | làm bước 5 |
| nút DOCK mờ, ghi "Chưa nối được với node docking" | node docking chưa chạy, hoặc laptop chưa nối được mini PC | xem terminal launch có báo lỗi đỏ không; xem lại `ROS_STATIC_PEERS` ở cả hai máy |
| "chưa docking: giờ của bánh xe chạy trước ... s" | STM32 dán giờ sớm hơn mini PC, EKF giữ tin lại nên vị trí xe tới trễ đúng chừng đó. Mỗi lần bật máy lệch một số khác | trong `odom_frame_publisher.py` của `yumi_robot_pkg`, thay hai dòng `if out.header.stamp...` bằng `out.header.stamp = self.get_clock().now().to_msg()` rồi mở lại launch. Xem bằng `ros2 topic delay /odom/stm32`: phải gần 0 |
| cửa sổ trên laptop có số đo nhưng ảnh giật | Wi-Fi yếu, ảnh cần khoảng 70 Mbit/s | không ảnh hưởng docking; đổi sang Wi-Fi 5 GHz hoặc dây mạng |
| log ghi `could not connect to display` | vào SSH thường nên không có màn hình | không sao, camera vẫn chạy; hoặc mở theo mục Làm việc qua SSH |
| bấm DOCK, xe đứng im, "Nav2 chưa sẵn sàng" | chưa định vị nên Nav2 chưa mở | bấm **2D Pose Estimate** trong RViz. Đã bấm rồi mà vẫn vậy, và log có dòng `failed to send response`: Nav2 kẹt lúc mở vì CPU quá tải, tắt launch rồi mở lại |
| đang lùi mà xe đứng im | nguồn khác đang giữ quyền lái, hoặc dừng khẩn | `ros2 topic echo /velocity_arbiter/state` |
| dừng trước đích vài cm rồi báo "lùi quá lâu" | lệnh quá nhỏ, bánh không quay | `min_linear_speed` phải bằng `V_MIN_EFF` trong firmware STM32 (0,05) |
| báo "xoay quá lâu" | như trên, khi xoay | `min_angular_speed` phải bằng `W_MIN_EFF` trong firmware STM32 (0,25) |
| "vướng vật cản" mà xung quanh trống | lidar thấy chính thân xe hoặc camera | xem lớp "LiDAR ghep" trong RViz có điểm nào nằm trong khung xe |
| dock xong lần nào cũng lệch về một bên | `camera.y` hoặc `camera.yaw` sai | làm lại bước 4 |
| dock xong lần nào cũng xa hoặc gần hơn 20 cm | `camera.x` hoặc `black_edge` sai | làm lại bước 3 rồi bước 4 |
| "mất dữ liệu odom" hoặc "lidar" | EKF hoặc lidar ngừng phát. Đang lùi thì xe đứng chờ, có lại dữ liệu và đường trống đủ 5 s thì lùi tiếp | `ros2 topic hz /odometry/filtered` và `/merged` |
| "mất dữ liệu độ sâu camera" | camera mở mà không bật độ sâu | `ros2 topic hz /camera/camera/depth/image_rect_raw` phải gần 15 Hz; mở lại `camera.launch.py` |
| "camera bị che, ...% ảnh không đo được độ sâu" | có gì đó sát mắt kính, hoặc sàn, tường quá bóng | lau kính; nếu bình thường số đó đã cao thì tăng `depth.max_missing` |
| xe CHỜ mãi mà đường trống | dòng chữ ghi vật ở đâu và cảm biến nào thấy. "camera thấy": thường là sàn bị nhận nhầm. "lidar thấy" sát hông xe: có vật vừa được đặt cạnh đường lùi | làm lại bước 4d; dời vật ra xa hơn 15 cm, hoặc bấm HỦY rồi DOCK lại |

## Cách hoạt động

Gốc của mọi thứ là một câu hỏi: **xe đang ở đâu so với tag?** Từ đó rẽ ra hai giai đoạn, vì mỗi nguồn định vị
trả lời tốt ở một tầm khác nhau.

```
                      xe ở đâu so với tag?
               ┌──────────────┴──────────────┐
      ở xa, chưa thấy tag              ở gần, đã thấy tag
      hỏi AMCL (lidar + map)           hỏi camera (AprilTag)
      sai vài cm tới 10 cm             sai vài mm
               │                              │
      Nav2 + RPP chạy tiến             đường bậc 5 + bộ bám, chạy lùi
      tới pre-dock                     tới khi đuôi cách tường 20 cm
```

| Trạng thái | Xe làm gì | Xong khi |
|---|---|---|
| `NAVIGATE` | Nav2 đưa xe tới pre-dock: đuôi cách tường 1,0 m, lưng quay về tag. Đang đứng sẵn ở đó thì bỏ qua | Nav2 báo tới (sai số 0,10 m; 0,10 rad) |
| `SEARCH` | đứng yên nhìn; không thấy thì xoay 30° mỗi bên | đo được tag 8 lần (khoảng 0,3 s), lập đường và lùi luôn |
| `FACE` | chỉ khi không lập được đường từ chỗ đang đứng: xoay cho đuôi vuông góc tường rồi lập lại | lệch dưới 0,02 rad |
| `REVERSE` | lùi theo đường bậc 5, tối đa 0,08 m/s; vừa lùi vừa đo tag để nối lại đường. Mất tag thì bám tiếp đường cũ, chậm lại còn 0,05 m/s | đuôi cách tường 20 cm |
| `WAIT` | có vật trên đường lùi: đứng yên tại chỗ, xem [Chờ vật cản](#chờ-vật-cản) | đường trống đủ 5 s liên tục thì lùi tiếp; vẫn vướng sau 5 phút thì `FAILED` |
| `ALIGN` | đứng yên đo lại từ đầu; chỉ khi ngoài sai số mới xoay cho thẳng rồi đo lại, tối đa 3 lần | 5 lần đo liền trong sai số: khoảng cách ±3 cm, lệch ngang ±5 cm, góc ±5° |
| `DOCKED` | dừng | |
| `FAILED` | dừng | đã thử 10 lần, hoặc đã chờ vật cản 5 phút |

Bước nào hỏng (không thấy tag, mất tag quá 2,5 s, dừng lệch) đều tính là một lần thử và quay về
`NAVIGATE`. Khi đã từng thấy tag, lần sau pre-dock được tính từ **vị trí tag camera đo được**, không dùng số khai tay nữa.

Ba phép tính chính:

1. **Vị trí tag trong odom.** Góc của tag đọc từ xa rung nhiều, lại gần thì chính xác, nên mỗi lần đo ở khoảng cách $d$
   có trọng số $w = 1/d^4$ rồi lấy trung bình. Số đo gần tự lấn át số đo xa.
2. **Đích của xe.** $\mathbf{p}_{dock} = \mathbf{p}_{tag} + (0{,}20 + 0{,}50)\,\mathbf{n}$, với $\mathbf{n}$ là hướng từ tường nhìn ra,
   0,20 m là khoảng hở và 0,50 m là từ `base_link` tới đuôi (`robot.tail`).
3. **Đường lùi.** $y(q) = a_0 + a_1 q + \dots + a_5 q^5$ nối chỗ đang đứng với đích, sao cho hai đầu trùng vị trí, trùng hướng và
   độ cong bằng 0. Khi lại gần mà đích dịch quá 4 mm, đường được nối lại từ chỗ xe đang đứng. `quintic.py` và
   `tracker.py` lấy từ `dock_shape_sim`.

**Vì sao lệnh xoay phải chia thành nhịp?** Mạch STM32 có hai mức tối thiểu để bánh khỏi đứng im: lệnh xoay nhỏ hơn 0,25 rad/s bị
nâng lên 0,25, lệnh chạy nhỏ hơn 0,05 m/s bị nâng lên 0,05. Bộ bám xin xoay 0,05 rad/s để nắn đuôi thì xe xoay nhanh gấp 5, quá đà,
rồi nắn ngược lại. Vì vậy `TurnPulses` (trong `tracker.py`) cộng dồn góc còn nợ, đủ một nhịp mới gửi 0,25 rad/s trong 0,15 s:

$$\bar\omega = 0{,}25 \cdot \frac{\text{thời gian xoay}}{\text{tổng thời gian}}$$

Xin 0,05 rad/s thì xoay 0,15 s rồi nghỉ 0,6 s, trung bình vẫn đúng 0,05.

Điểm lidar nằm sâu hơn 5 cm trong khung xe (`footprint.self_depth`) là chính thân xe nên bị bỏ qua. Bộ lọc 270° của robot
vẫn để lọt vài điểm như vậy ở sát mép vùng cắt. Nav2 không vướng vì costmap tự xóa vùng dưới thân xe.

Mỗi lần bấm DOCK, số liệu 20 Hz (lệnh, vị trí xe, vị trí tag) được ghi vào `~/.ros/yumi_docking/<ngày_giờ>.csv` để xem lại khi hỏng.

Trước khi lùi, node kiểm tra hai điều: thân xe quét dọc đường có chạm điểm lidar nào không, và tag có nằm trong góc
nhìn suốt đường không.

### Chờ vật cản

Gốc là một câu hỏi, hỏi lại 20 lần mỗi giây: **thân xe đi hết đoạn đường còn lại thì có quét trúng vật nào không?** Trúng thì đứng yên
chờ, không trúng thì lùi. Phần khó là biết vật nằm ở đâu, vì không cảm biến nào thấy hết:

| Vật | Lidar | Độ sâu camera |
|---|---|---|
| ống chân, chân ghế | thấy | thấy |
| mũi giày, hộp thấp dưới tia lidar | không | thấy |
| vật thấp thò vào sát hai góc đuôi, gần hơn 40 cm | không | không |

Hai cái **cùng gộp vào một phép kiểm tra**: một trong hai thấy vướng là dừng, cả hai thấy trống mới đi. Dòng cuối của bảng thì
không cảm biến nào thấy, nên dùng một suy luận: mũi giày luôn đi cùng ống chân. Có ống chân **vừa bước tới** cách đường lùi chưa đủ 15 cm
(`footprint.foot_room`) là chờ luôn. Vật đã nằm sẵn ở đó lúc bắt đầu lùi, ví dụ cái tủ, thì không tính.

![Cách camera tìm vật thấp](docs/do_sau.png)

**Từ ảnh độ sâu ra vật thấp.** Pixel ở cột $u$, dòng $v$ có độ sâu $Z$ thì điểm đó cao hơn sàn

$$h = H - Z\,\frac{v - c_y}{f_y}, \qquad \text{coi là vật khi } h > h_0 + k\,r$$

| Ký hiệu | Nghĩa | Giá trị |
|---|---|---|
| $h$ | điểm đó cao hơn sàn bao nhiêu | m |
| $u, v$ | cột và dòng của pixel trong ảnh, $v$ đếm từ trên xuống | pixel |
| $H$ | mắt kính cao hơn sàn | 0,095 m |
| $Z$ | độ sâu camera đo được, dọc theo hướng nhìn | m |
| $c_y, f_y$ | dòng giữa ảnh và tiêu cự, camera tự gửi | pixel |
| $r$ | điểm đó cách camera bao xa trên mặt sàn | m |
| $h_0$ | thấp hơn mức này coi là sàn (`depth.clear`) | 0,03 m |
| $k$ | cộng thêm cho mỗi mét ra xa, để bù camera gắn hơi chúc (`depth.slope`) | 0,026 = $\tan 1{,}5^\circ$ |

Mỗi dải 2 cột ảnh chỉ giữ **điểm gần nhất** nhô lên khỏi sàn, nên cả ảnh rút lại còn khoảng 100 điểm, giống như có thêm một lidar thấp.
Nhiễu bị bỏ bằng hai cách: vật phải hiện trong ít nhất 2 trên 3 ảnh liên tiếp, và phải có ít nhất 5 pixel cùng thấy.

**Không thấy gì khác với thấy trống.** Lidar im quá 1 s, độ sâu im quá 1 s, hoặc quá nửa ảnh không đo được độ sâu thì đều coi như
đang vướng: xe đứng chờ. Người đứng che mất tag ngay từ đầu thì xe cũng chờ, không xoay đi tìm tag.

Muốn chỉ dùng lidar thì đặt `depth.use: false` trong `config/docking.yaml`: camera cũng tự không bật độ sâu.

### Từ hai tag thành một đích

Gốc: xe cần **một** đích, còn camera thấy **hai** tag. Node `tag_target` đổi hai thành một, đặt tên khung là `dock_tag`.

```
nhìn vào tờ giấy                 y
   ┌───────┐          ┌───────┐  ↑
   │ ID 6  │    ●     │ ID 7  │  └─→ x      z hướng ra phía bạn
   └───────┘ dock_tag └───────┘
     -0,0426     0     +0,0426
```

1. `apriltag` tìm 4 góc của mỗi tag trên ảnh, đơn vị pixel. Hai tag cho 8 góc.
2. `measured.yaml` cho biết 8 góc đó nằm ở đâu trên giấy, tính từ `dock_tag`, đơn vị mét.
3. Tìm vị trí $\mathbf{R}, \mathbf{t}$ của tờ giấy sao cho chiếu 8 điểm $\mathbf{X}_i$ lên ảnh thì trùng 8 góc $\mathbf{u}_i$ nhất:

$$\min_{\mathbf{R},\,\mathbf{t}} \sum_{i=1}^{8} \left\| \pi\!\left(\mathbf{K}(\mathbf{R}\mathbf{X}_i + \mathbf{t})\right) - \mathbf{u}_i \right\|^2, \qquad \pi(x, y, z) = (x/z,\ y/z)$$

Vì sao dùng cả hai? Góc xoay đọc được nhờ mép gần trông to hơn mép xa. Tờ giấy càng rộng thì khác biệt càng rõ. Tính thử với
góc tag rung 0,1 pixel, sai số góc xoay trong 95% số lần đo:

| Khoảng cách | một tag | cả hai tag |
|---|---|---|
| 1,0 m | 10,8° | 2,7° |
| 0,5 m | 1,6° | 0,7° |
| 0,3 m | 0,6° | 0,2° |

Một tag bị che thì vẫn tính ra đúng `dock_tag` từ tag còn lại, chỉ rung hơn. Tờ giấy dán ngược đầu cũng không sao, vì góc nào
là trên, dưới được xếp theo chiều của ảnh.

### Dữ liệu đi đâu

```
┌──────────────── một tiến trình: camera_container ─────────────────┐
│ D435i -> camera -> image_raw -> rectify -> image_rect -> apriltag │-> /detections -> tag_target -> TF dock_tag
│            │                                  └-> resize ─────────│-> small/image_raw -> cửa sổ, RViz
│            └-> depth/image_rect_raw (212x120, 15 Hz, 51 kB) ──────│-> dock_node (vật thấp)
└───────────────────────────────────────────────────────────────────┘
measured.yaml -> TF base_link -> camera_link; vị trí từng tag -> tag_target

cửa sổ docking, hoặc cột Docking của robot_ui:
               --WASD--> /cmd_vel_sources/teleop  ----\
Nav2 ------------------> /cmd_vel_sources/navigation -> velocity_arbiter -> /cmd_vel -> STM32
dock_node -------------> /cmd_vel_sources/docking ----/

               --DOCK--> /dock/start (pre-dock chuẩn) hoặc /dock/start_from (pre-dock đã lưu) -> dock_node
               --HỦY---> /dock/cancel -> dock_node
dock_node -------------> /dock/status (JSON: trạng thái, lần thử, số đo, lý do hỏng) -> cửa sổ, cột Docking
```

Vì sao gộp một tiến trình? Mỗi ảnh màu nặng $848 \times 480 \times 3 \approx 1{,}2$ MB, 30 ảnh mỗi giây. Để mỗi node một tiến trình thì
ảnh phải đi qua DDS và bị rớt gần hết, tag chỉ còn 2 tới 3 lần mỗi giây. Chung tiến trình thì node sau đọc thẳng vùng nhớ của
node trước. Cửa sổ và RViz là tiến trình khác nên chỉ nhận ảnh thu nhỏ một nửa.

Không cần cửa sổ thì gọi `ros2 service call /dock/start std_srvs/srv/Trigger` hoặc `/dock/cancel`.

### Nav2 dùng cấu hình nào

Đúng Nav2 mà nút **Bật Nav2 và RViz** của `robot_ui` đang chạy: cùng `NAV2_BRINGUP.launch.py`, cùng
`yumi_robot_pkg/config/nav2_gostraight.yaml`, cùng hai bộ lọc lidar 270°. **File gốc không bị sửa.**

| Cách mở | Nav2 lấy từ đâu | Sai số tới pre-dock |
|---|---|---|
| chỉ chạy `docking_real.launch.py` | launch mở Nav2, đè thêm `config/nav2_real.yaml` | 0,10 m; 0,10 rad |
| `robot_ui` mở Nav2 | dùng luôn Nav2 của `robot_ui` | bình thường 0,25 m; 0,25 rad. Bấm DOCK thì `dock_node` siết còn 0,10 m; 0,10 rad, tới pre-dock xong trả lại số cũ |

`config/nav2_docking.yaml` là bộ số chỉnh cho mô phỏng (cửa trong Gazebo hẹp hơn thật), robot thật không nạp.

## File

| File | Nội dung |
|---|---|
| `config/measured.yaml` | số đo bằng thước, file duy nhất phải sửa khi lắp lên xe |
| `config/docking.yaml` | cách docking chạy: khoảng cách, tốc độ, sai số cho phép, số lần thử |
| `config/nav2_real.yaml` | hai dòng Nav2 khác với `robot_ui` (sai số tới đích) |
| `config/nav2_docking.yaml` | bộ số Nav2 cho mô phỏng, robot thật không nạp |
| `config/apriltag.yaml` | họ tag, cách dò góc. ID và cạnh tag lấy từ `measured.yaml` |
| `config/predock_saved.yaml` | pre-dock đã lưu, tự tạo khi lưu lần đầu. `robot_ui` ghi kèm tên map (`map: ...`), cửa sổ docking thì không |
| `launch/camera.launch.py` | driver camera, nắn ảnh, nhận diện tag (chung một tiến trình), vị trí camera trên xe |
| `launch/docking_real.launch.py` | gọi `NAV2_BRINGUP.launch.py`, `camera.launch.py`, node docking, cửa sổ |
| `launch/window.launch.py` | chỉ cửa sổ docking |
| `yumi_apriltag_real/dock_node.py` | các trạng thái docking, đọc cảm biến, gửi lệnh |
| `yumi_apriltag_real/goal_tolerance.py` | siết sai số tới đích của Nav2 lúc docking rồi trả lại |
| `yumi_apriltag_real/dock_panel.py` | cửa sổ docking, kế thừa cửa sổ xem tag `wasd_view.py` |
| `yumi_apriltag_real/dock_states.py`, `tag_watch.py` | chữ và đèn của từng trạng thái; theo dõi thấy hay mất tag. Cửa sổ docking và `robot_ui` dùng chung |
| `yumi_apriltag_real/tag_target.py` | từ các tag nhìn thấy tính ra khung `dock_tag` |
| `yumi_apriltag_real/measure.py` | lệnh `measure` |
| `yumi_apriltag_real/depth_scan.py`, `depth_check.py` | từ ảnh độ sâu ra vật thấp; lệnh `depth_check` |
| `yumi_apriltag_real/obstacle_wait.py` | đếm giờ lúc chờ vật cản: 5 s trống thì đi, 5 phút thì bỏ |
| `yumi_apriltag_real/settings.py` | đọc `measured.yaml`, ghép file Nav2 |
| `yumi_apriltag_real/dock_geometry.py`, `tag_geometry.py` | tính tư thế xe so với tag |
| `yumi_apriltag_real/quintic.py`, `tracker.py` | đường bậc 5 và bộ bám |
| `yumi_apriltag_real/teleop_control.py`, `predock_store.py` | tăng giảm tốc theo phím; đọc ghi pre-dock đã lưu |
| `test/` | kiểm tra phần tính toán: `python3 -m pytest -q test` |
| `tools/make_tag.py` | tạo ảnh tag ID khác |
