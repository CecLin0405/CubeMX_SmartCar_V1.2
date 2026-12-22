# CubeMX\_SmartCar\_V1.2

STM32F103C8T6 智能小车工程，CubeMX 负责生成底层初始化（GPIO / TIM / I2C / USART），用户代码按功能拆分到 `Core/Src` 与 `Core/Inc` 下的独立模块。

工程已用 **Keil MDK + Arm Compiler 6.24** 编译通过：0 Error / 0 Warning，Code 约 19.7 KB，RO-data 690 B，RW-data 16 B，ZI-data 2216 B。

当前 `main.c` 的 USER CODE 只有三行有效调用：`App\\\_Init()`、`App\\\_Loop()` 和包含 `app.h`。

\---

## 1\. 快速开始

1. 用 Keil MDK 打开 `MDK-ARM/SmartCar\\\_V1.2.uvprojx`。

> \\\*\\\*注意：不要从含中文的 `比赛\\\\` 路径打开本工程。\\\*\\\* 工程配置和编译本身正常，但 Keil 的动态语法检查遇到中文路径会解析不了 `#include`，导致 `main.c` 里出现红叉或“头文件找不到”的提示。本机已创建全英文目录联接入口 `C:\\\\Users\\\\Lenovo\\\\Desktop\\\\CubeMX\\\_SmartCar\\\_V1.2`（指向 `桌面\\\\比赛\\\\CubeMX\\\_SmartCar\\\_V1.2`），请从这个入口打开 `C:\\\\Users\\\\Lenovo\\\\Desktop\\\\CubeMX\\\_SmartCar\\\_V1.2\\\\MDK-ARM\\\\SmartCar\\\_V1.2.uvprojx`。

2. 工程已切换到 **Arm Compiler 6**。如果本机只有 AC5，可在 `Options for Target → Target → ARM Compiler` 中改回 AC5；源码使用 C99，没有只依赖 AC6 的语法。
3. 编译、SWD 下载。串口为 **USART1，PA9 TX / PA10 RX，115200 8N1**。
4. 上电后先保持小车静止约 1 秒（MPU 初始化和陀螺仪零偏校准），然后每 500 ms 打印一帧传感器数据。

上电默认行为：

* 电机 PWM 全部为 0，**不会自动转动**；
* 舵机先给 `SERVO\\\_PULSE\\\_ZERO\\\_US`（默认 1500 us）；
* 编码器和 MPU 初始化；
* 主循环只做周期采样和串口自检，没有闭环控制。

> 重新用 CubeMX 生成代码时，CubeMX 会保留 `USER CODE` 和自定义 `Core/Src` 文件，但\\\*\\\*可能重写 Keil 工程\\\*\\\*。生成后请检查：
> 1. `Application/User/Modules` 组是否还在；不在就重新把 `Core/Src` 下的 8 个模块 `.c` 文件加入工程；
> 2. Target 的编译器版本是否仍为 AC6；
> 3. Include 路径是否仍包含 `Core/Inc`。

\---

## 2\. 文件结构

```text
Core/
├─ Src/
│  ├─ main.c              CubeMX 生成的外设初始化；用户区只调用 App
│  ├─ app.c               任务调度、上电自检、周期串口输出
│  ├─ ir\\\_sensor.c         五路红外读取、解析、状态判断
│  ├─ servo.c             舵机 PWM 和角度控制
│  ├─ motor.c             双路电机 PWM、正反转、滑行、刹车
│  ├─ encoder.c           编码器计数、转速、方向、总圈数
│  ├─ odometry.c          左右轮位移、中心位移、累计里程
│  ├─ mpu6500.c           MPU-6500 初始化、原始数据读取
│  ├─ attitude.c          六轴 Mahony 姿态解算
│  └─ tim.c / i2c.c / usart.c / gpio.c   CubeMX 生成
└─ Inc/
   ├─ main.h              CubeMX 引脚宏
   ├─ app.h
   ├─ ir\\\_sensor.h
   ├─ servo.h
   ├─ motor.h
   ├─ encoder.h
   ├─ odometry.h
   ├─ mpu6500.h
   ├─ attitude.h
   └─ 其他 CubeMX 头文件
```

Keil 工程新增了 `Application/User/Modules` 源码组，包含 `app.c` 和 7 个硬件模块。所有可调参数都放在对应头文件顶部，用宏定义。

\---

## 3\. 模块接口

### 3.1 红外模块 `ir\\\_sensor.c/.h`

引脚：IR1..IR5 = PA2、PA3、PA4、PA5、PB0，上拉输入。当前硬件 **低电平表示检测到黑线**；红外模块在超出检测距离时也会输出低电平。

```c
uint8\\\_t IR\\\_ReadRaw(void);
IR\\\_LineState\\\_t IR\\\_Parse(uint8\\\_t raw\\\_mask, int16\\\_t \\\*position);
void IR\\\_ReadAndParse(IR\\\_LineInfo\\\_t \\\*info);
const char \\\*IR\\\_StateName(IR\\\_LineState\\\_t state);
```

* bit0 = IR1（最左）… bit4 = IR5（最右）。
* 原始掩码中 1 表示“有效电平”，默认即低电平。
* `IR\\\_Parse()` 用权重平均计算位置：IR1..IR5 权重默认 -2000、-1000、0、+1000、+2000。负值表示线在车中心左侧。
* 状态含义：

|状态|含义|
|-|-|
|`IR\\\_LINE\\\_STATE\\\_LOST`|五位都没有检测到线|
|`IR\\\_LINE\\\_STATE\\\_LEFT`|线在中心左侧|
|`IR\\\_LINE\\\_STATE\\\_CENTER`|加权位置为 0|
|`IR\\\_LINE\\\_STATE\\\_RIGHT`|线在中心右侧|
|`IR\\\_LINE\\\_STATE\\\_ALL\\\_LOW`|五位全低：**全黑或全部超出量程，硬件无法区分**|

`IR\\\_LineInfo\\\_t.valid` 只在 LEFT / CENTER / RIGHT 时为 1；LOST 和 ALL\_LOW 都视为无效位置。若实际比赛场地需要把“全黑”当作特殊十字路口，请先在硬件上确认全低的原因，再在应用层另行处理，不要把 ALL\_LOW 直接当成有效巡线位置。

常用代码：

```c
IR\\\_LineInfo\\\_t ir;
IR\\\_ReadAndParse(\\\&ir);
if (ir.valid) {
    /\\\* ir.position 可直接送入巡线控制，负值向左 \\\*/
}
```

可调宏：`IR\\\_SENSOR\\\_ACTIVE\\\_LOW`、`IR\\\_WEIGHT\\\_IR1..IR5`。

\---

### 3.2 舵机模块 `servo.c/.h`

引脚：TIM1\_CH1 / PA8，50 Hz；TIM1 计数 1 MHz，CCR 就等于微秒数。

```c
HAL\\\_StatusTypeDef Servo\\\_Init(void);       /\\\* 启动 PWM 并回到零位脉宽 \\\*/
void Servo\\\_SetPulseUs(uint16\\\_t pulse\\\_us); /\\\* 500..2500 us，越界自动钳位 \\\*/
void Servo\\\_SetAngleDeg(float angle\\\_deg);  /\\\* 角度软限位 + 分段线性映射 \\\*/
uint16\\\_t Servo\\\_GetPulseUs(void);
```

`Servo\\\_SetAngleDeg()` 以 `SERVO\\\_ANGLE\\\_ZERO\\\_DEG` 为零位，分负角度和正角度两段映射，保证软件零位严格对应 `SERVO\\\_PULSE\\\_ZERO\\\_US`。默认角度范围是 -90°..+90°，这是软件范围，不代表机械允许范围；装上夹爪前必须先调零并缩小到安全范围。

可调宏：`SERVO\\\_PULSE\\\_MIN\\\_US`、`SERVO\\\_PULSE\\\_ZERO\\\_US`、`SERVO\\\_PULSE\\\_MAX\\\_US`、`SERVO\\\_ANGLE\\\_MIN\\\_DEG`、`SERVO\\\_ANGLE\\\_ZERO\\\_DEG`、`SERVO\\\_ANGLE\\\_MAX\\\_DEG`。

\---

### 3.3 电机模块 `motor.c/.h`

引脚和通道：

|电机|引脚|TIM4 通道|
|-|-|-|
|左后轮 AIN1 / AIN2|PB6 / PB7|CH1 / CH2|
|右后轮 BIN1 / BIN2|PB8 / PB9|CH3 / CH4|

```c
HAL\\\_StatusTypeDef Motor\\\_Init(void);
void Motor\\\_SetPwm(int16\\\_t left\\\_pwm, int16\\\_t right\\\_pwm);
void Motor\\\_SetPwmOne(Motor\\\_Id\\\_t motor, int16\\\_t pwm);
void Motor\\\_SetDuty(float left\\\_percent, float right\\\_percent);
void Motor\\\_SetDutyOne(Motor\\\_Id\\\_t motor, float percent);
void Motor\\\_Coast(void);
void Motor\\\_Brake(void);
```

* PWM 范围 -3599..+3599，20 kHz；正值为前进，负值为倒车，0 为滑行。
* 快衰减：IN1=PWM/IN2=0 或 IN1=0/IN2=PWM。
* `Motor\\\_Brake()` 让两路输入同时高电平，只建议短时间使用。
* `MOTOR\\\_LEFT\\\_INVERT` / `MOTOR\\\_RIGHT\\\_INVERT` 置 1 可在软件中翻转对应轮子的方向，不必改线。
* **换向前请先在应用层让 PWM 回 0，等待 20–50 ms 再给反向输出。** 驱动函数不做阻塞延时。

可调宏：`MOTOR\\\_PWM\\\_MAX`、`MOTOR\\\_LEFT\\\_INVERT`、`MOTOR\\\_RIGHT\\\_INVERT`、`MOTOR\\\_BRAKE\\\_LEVEL`。

\---

### 3.4 编码器模块 `encoder.c/.h`

引脚：左编码器 TIM2\_CH1/CH2 = PA0/PA1；右编码器 TIM3\_CH1/CH2 = PA6/PA7。硬件正交模式 TI1+TI2，四倍频。

```c
HAL\\\_StatusTypeDef Encoder\\\_Init(void);
void Encoder\\\_Update(void);

const Encoder\\\_Info\\\_t \\\*Encoder\\\_GetInfo(Encoder\\\_Id\\\_t encoder);
int32\\\_t Encoder\\\_GetDeltaCounts(Encoder\\\_Id\\\_t encoder);
int32\\\_t Encoder\\\_GetTotalCounts(Encoder\\\_Id\\\_t encoder);
float Encoder\\\_GetSpeedRpm(Encoder\\\_Id\\\_t encoder);
Encoder\\\_Direction\\\_t Encoder\\\_GetDirection(Encoder\\\_Id\\\_t encoder);
float Encoder\\\_GetTotalRevolutions(Encoder\\\_Id\\\_t encoder);
```

`Encoder\\\_Info\\\_t` 包含：

|字段|单位 / 含义|
|-|-|
|`delta\\\_counts`|本次更新周期内的有符号计数增量|
|`total\\\_counts`|上电/初始化以来的有符号累计计数|
|`total\\\_revolutions`|输出轴（车轮）累计圈数|
|`speed\\\_rpm`|输出轴（车轮）转速，RPM|
|`direction`|+1 正转/前进，-1 反转，0 停止|

实现说明：

* TIM2 / TIM3 是 16 位计数器，使用无符号 16 位差分再按需要减去 65536，能正确跨 0xFFFF → 0x0000 和反方向回绕；
* 累计计数是 32 位有符号，输出轴总圈数由累计计数按 `COUNTS\\\_PER\\\_OUTPUT\\\_REV` 换算；
* 转速使用 `HAL\\\_GetTick()` 测实际时间差，不要求调用周期严格等于某个值；
* 转速低于 `ENCODER\\\_SPEED\\\_STOP\\\_RPM` 时判为停止；
* `ENCODER\\\_LEFT\\\_INVERT` / `ENCODER\\\_RIGHT\\\_INVERT` 可以翻转单侧计数方向。**正方向定义必须和电机“前进”一致。**

默认换算参数：

```c
COUNTS\\\_PER\\\_OUTPUT\\\_REV = 11 (PPR) × 21.3 (减速比) × 4 (四倍频) = 937.2
```

**21.3 只是接线资料里的示例值，必须按实际电机铭牌或手转一圈实测修正 `ENCODER\\\_GEAR\\\_RATIO`。** 手转输出轴一圈，读取 `total\\\_counts`，减去起点后应接近 `11 × 实际减速比 × 4`。

\---

### 3.5 里程模块 `odometry.c/.h`

```c
void Odometry\\\_Init(void);      /\\\* 记录当前编码器累计值为起点 \\\*/
void Odometry\\\_Reset(void);     /\\\* 距离和里程清零，当前编码器值作为新起点 \\\*/
void Odometry\\\_Update(void);    /\\\* 在 Encoder\\\_Update() 之后调用 \\\*/
void Odometry\\\_Get(Odometry\\\_Data\\\_t \\\*data);

float Odometry\\\_GetLeftDistanceM(void);
float Odometry\\\_GetRightDistanceM(void);
float Odometry\\\_GetCenterDistanceM(void);
float Odometry\\\_GetTotalMileageM(void);
```

* 左右轮位移由各自累计计数除以 `ODOMETRY\\\_COUNTS\\\_PER\\\_METER` 得到；
* 中心位移 = (左 + 右) / 2；
* `total\\\_mileage\\\_m` 累加中心位移的绝对值，是“走过的路径里程”，不是到原点的直线距离；原地差速旋转时中心位移为 0，里程不增加；
* 距离和里程相对最近一次 `Odometry\\\_Init()` / `Odometry\\\_Reset()`；原点保存的是编码器累计值，所以不要在运行中再调用 `Encoder\\\_Init()` 后不重置里程；
* 默认轮径 65 mm，需按实际轮胎磨损和打滑情况修正 `ODOMETRY\\\_WHEEL\\\_DIAMETER\\\_MM`。建议让车直线走 1 m 核对输出。

\---

### 3.6 陀螺仪 / IMU 模块 `mpu6500.c/.h`

器件：MPU-6500，I2C2（PB10/PB11），7 位地址 0x68，WHO\_AM\_I 应为 0x70。

```c
HAL\\\_StatusTypeDef MPU6500\\\_Init(void);
HAL\\\_StatusTypeDef MPU6500\\\_ReadWhoAmI(uint8\\\_t \\\*who\\\_am\\\_i);
HAL\\\_StatusTypeDef MPU6500\\\_ReadRaw(MPU6500\\\_Raw\\\_t \\\*raw);
HAL\\\_StatusTypeDef MPU6500\\\_ReadGyroRaw(int16\\\_t \\\*x, int16\\\_t \\\*y, int16\\\_t \\\*z);
```

* `MPU6500\\\_ReadRaw()` 一次连读 14 字节：三轴加速度、温度、三轴角速度；
* `MPU6500\\\_ReadGyroRaw()` 只读 6 字节角速度原始值；
* 初始化会检查 WHO\_AM\_I，再复位、唤醒、配置采样率、低通滤波和量程；
* 默认陀螺仪量程 **±500 dps（65.5 LSB/dps）**，加速度量程 **±4 g（8192 LSB/g）**，采样分频 9（约 100 Hz）；
* 修改 `MPU6500\\\_GYRO\\\_FS\\\_SEL` 或 `MPU6500\\\_ACCEL\\\_FS\\\_SEL` 时，必须同时修改对应的 `MPU6500\\\_GYRO\\\_LSB\\\_PER\\\_DPS` / `MPU6500\\\_ACCEL\\\_LSB\\\_PER\\\_G`，否则姿态解算会缩放错误。具体对应关系写在头文件注释里。

\---

### 3.7 姿态模块 `attitude.c/.h`

```c
HAL\\\_StatusTypeDef Attitude\\\_Init(void);
HAL\\\_StatusTypeDef Attitude\\\_Update(float dt\\\_s);
void Attitude\\\_Reset(void);
void Attitude\\\_GetEulerDeg(float \\\*roll\\\_deg, float \\\*pitch\\\_deg, float \\\*yaw\\\_deg);
```

`Attitude\\\_Init()` 会调用 `MPU6500\\\_Init()`，然后执行陀螺仪启动校准；所以应用层不需要再单独调用一次 `MPU6500\\\_Init()`。

算法是**六轴 Mahony 互补滤波**：

* 陀螺仪角速度直接积分四元数；
* 加速度计归一化后估计重力方向，叉乘误差反馈修正 roll/pitch；
* 可选积分项（默认 Ki = 0）；
* 姿态由四元数转换为 ZYX 欧拉角；
* **没有磁力计，yaw 只能靠陀螺仪积分，会缓慢漂移，不能作为绝对航向。** 若需要绝对 yaw，可在静止时软件清零，或后续加磁力计/视觉/其他参考；
* 上电时 `ATTITUDE\\\_CALIBRATE\\\_GYRO = 1` 会采样 200 次，约 1 秒左右。**校准时小车必须静止**，否则零偏会把实际运动当成偏差；
* 更新周期由调用者传入 `dt\\\_s`，示例为 10 ms。`dt\\\_s` 超过 `ATTITUDE\\\_MAX\\\_DT\\\_S` 会被钳位，避免卡顿后积分跳变；
* 加速度模长不在 0.5–1.5 g 时，该帧不参与倾斜修正，减少车辆加减速对 roll/pitch 的影响。

传感器安装：

* 默认假设 MPU 板轴与车体轴一致：X 向前、Y 向左、Z 向上；
* 如果某个轴装反，把 `ATTITUDE\\\_AXIS\\\_X\\\_SIGN / Y\\\_SIGN / Z\\\_SIGN` 改为 `-1.0f`；
* 如果板子旋转了 90°，仅改符号不够，需要修改轴映射，或 mechanically 转正安装；
* 车体姿态定义使用四元数转 ZYX 欧拉角，`roll`、`pitch` 由重力修正，`yaw` 为陀螺仪积分。

可调宏：`ATTITUDE\\\_USE\\\_ACCEL`、`ATTITUDE\\\_CALIBRATE\\\_GYRO`、`ATTITUDE\\\_MAHONY\\\_KP`、`ATTITUDE\\\_MAHONY\\\_KI`、`ATTITUDE\\\_GYRO\\\_CALIB\\\_SAMPLES`、`ATTITUDE\\\_MAX\\\_DT\\\_S`、`ATTITUDE\\\_AXIS\\\_\\\*\\\_SIGN`。

\---

## 4\. 应用调度与自检 `app.c/.h`

`main.c` 在 CubeMX 生成的外设初始化完成后调用：

```c
App\\\_Init();
while (1)
{
    App\\\_Loop();
}
```

`App\\\_Loop()` 用 `HAL\\\_GetTick()` 做非阻塞分时：

|任务|周期宏|默认周期|
|-|-|-|
|编码器更新 + 里程更新|`APP\\\_ENCODER\\\_PERIOD\\\_MS`|10 ms|
|姿态更新|`APP\\\_ATTITUDE\\\_PERIOD\\\_MS`|10 ms|
|串口自检输出|`APP\\\_TELEMETRY\\\_PERIOD\\\_MS`|500 ms|

自检帧字段说明（所有浮点量都按 ×10 的整数打印，避免启用浮点 `printf`）：

```text
IR=04 CENTER pos=0 | ENC L d=.. tot=.. rev10=.. rpm10=.. dir=.. | ...
```

|字段|含义|
|-|-|
|`IR`、`CENTER`、`pos`|原始掩码、状态名、加权位置|
|`ENC L/R d`|本次计数增量|
|`tot`|累计计数|
|`rev10`|输出轴累计圈数 × 10|
|`rpm10`|输出轴转速 × 10|
|`dir`|+1 前进，-1 反转，0 停止|
|`ODO c10`|中心位移（m）× 10|
|`ODO m10`|累计里程（m）× 10|
|`ATT r10/p10/y10`|roll / pitch / yaw（度）× 10|
|`ATT st`|最近一次姿态更新状态，0 为 HAL\_OK|

**自检串口发送是阻塞式 `HAL\\\_UART\\\_Transmit()`**，一帧约 30 ms。做电机闭环或姿态控制时，请把 `APP\\\_TELEMETRY\\\_PERIOD\\\_MS` 调大、关闭输出，或改成 DMA/空闲中断发送。不要把该自检循环直接当成实时控制循环。

自检只读传感器，不调用电机驱动，所以当前固件下载后电机不会转动。验证电机时，在应用层用低占空比单独调用：

```c
Motor\\\_SetDuty(10.0f, 10.0f);  /\\\* 轮子悬空、低占空比测试 \\\*/
```

\---

## 5\. 上电调试建议

1. 先不接电机和舵机，只接 3.3 V 逻辑电源、MPU、红外、编码器，测 3.3 V 和 GND。
2. 串口应看到 `SmartCar V1.2 boot`，以及 `init: servo=0 motor=0 encoder=0 mpu\\\_attitude=0`；非 0 表示对应 HAL 初始化失败。
3. 看 `WHO\\\_AM\\\_I` 是否为 0x70。若 I2C 失败，先查 PB10/PB11、上拉、AD0=GND、3.3 V。
4. 手转车轮，看 `ENC L/R tot` 是否增减；记录输出轴转一圈的计数，校准减速比。
5. 轮子悬空、低占空比给电机正转；若方向相反，分别调整 `MOTOR\\\_\\\*\\\_INVERT`；若编码器方向与前进相反，调整 `ENCODER\\\_\\\*\\\_INVERT`。
6. 装夹爪前先只给舵机中心脉冲，确认机械零位后再小范围调角度。
7. 五路红外逐个遮挡/照白纸，记录 `IR` 掩码；确认全低是全黑还是超量程。
8. 最后再装车轮、做 1 m 里程校准和姿态安装方向测试。

\---

## 6\. 已知边界与后续工作

* 本次只完成底层模块和自检，不包含巡线 PID、速度环、位置环、夹爪状态机、遥控或比赛流程。
* 五路红外无法区分“全黑”和“全部超量程”；不要把 `ALL\\\_LOW` 当可靠路线位置。
* 没有磁力计，yaw 会漂移；里程也没有航迹推算的 x/y 坐标和航向融合。
* 电机换向、堵转保护、欠压/过流保护不在模块内，需按比赛安全要求加在控制层或硬件。
* `ENCODER\\\_GEAR\\\_RATIO` 的 21.3 只是示例，`ODOMETRY\\\_WHEEL\\\_DIAMETER\\\_MM` 的 65 mm 也只是示例；不校准会导致转速和里程都是错的。
* 自检的阻塞式 UART 输出会影响实时性，正式控制前请处理。

\---

## 7\. 硬件引脚速查

|功能|引脚 / 外设|
|-|-|
|左电机 PWM|PB6/PB7 → TIM4\_CH1/CH2|
|右电机 PWM|PB8/PB9 → TIM4\_CH3/CH4|
|左编码器|PA0/PA1 → TIM2\_CH1/CH2|
|右编码器|PA6/PA7 → TIM3\_CH1/CH2|
|舵机|PA8 → TIM1\_CH1，50 Hz，500–2500 us|
|五路红外|PA2/PA3/PA4/PA5/PB0，上拉输入，低电平有效|
|MPU-6500|PB10/PB11 → I2C2，0x68，WHO\_AM\_I=0x70|
|调试串口|PA9 TX / PA10 RX，USART1，115200 8N1|
|SWD|PA13 / PA14|
|LED|PC13，低电平点亮|



