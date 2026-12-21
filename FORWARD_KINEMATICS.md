# سینماتیک مستقیم UR5 — ریاضیات و پیاده‌سازی

این سند ریاضیات پیاده‌سازی‌شده در بستهٔ سینماتیک مستقیم (FK) ربات UR5، قراردادهای
استفاده‌شده، فرمول‌ها، مثال‌های عددی حل‌شده و محل دقیق هر فرمول در کد را توضیح می‌دهد.

نسخهٔ مناسب چاپ و تهیهٔ PDF نیز در فایل [FORWARD_KINEMATICS.html](FORWARD_KINEMATICS.html)
قرار دارد.

کد FK به یک پرسش پاسخ می‌دهد:

> با داشتن شش زاویهٔ مفصل، چهارچوب `tool0` ربات UR5 در چهارچوب `base_link` ربات کجاست
> و جهت‌گیری آن چیست؟

این محاسبه کاملاً هندسی است: هیچ دینامیک، گرانش، بررسی برخورد یا محدودسازی محدودهٔ
مفاصل در آن دخالت ندارد.

---

## ۱. قراردادها و انواع داده

| کمیت | قرارداد |
| --- | --- |
| بردار مفاصل | `q = (q1, q2, q3, q4, q5, q6)` |
| ترتیب مفاصل | `shoulder_pan_joint`، `shoulder_lift_joint`، `elbow_joint`، `wrist_1_joint`، `wrist_2_joint`، `wrist_3_joint` |
| یکای مفاصل | رادیان |
| یکای طول | متر |
| تبدیل همگن | ماتریس ۴×۴ با قرارداد بردار ستونی: `p_A = T_A_B @ p_B` |
| چهارچوب موقعیت | چهارچوب `base_link` در URDF (همان چهارچوبی که PyBullet گزارش می‌دهد) |
| جهت‌گیری | کواترنیون واحد با ترتیب اسکالر-آخر `(qx, qy, qz, qw)` |
| چهارچوب مجری نهایی | چهارچوب `tool0` در URDF |

نوع دادهٔ خروجی عمومی، کلاس `Pose` در `teleop_contract.py` است:

```python
@dataclass
class Pose:
    position: tuple[float, float, float]              # (x, y, z) in metres
    orientation: tuple[float, float, float, float]    # (qx, qy, qz, qw)
```

توابع اصلی از بستهٔ `robotics.forward_kinematics` صادر می‌شوند:

```python
from robotics.forward_kinematics import (
    forward_kinematics,            # -> Pose
    forward_kinematics_transform,  # -> 4x4 T_base_tool
    forward_kinematics_all,        # -> list of seven 4x4 frames
    geometric_jacobian,            # -> 6x6 Jacobian
)
```

---

## ۲. دستگاه‌های مختصات

فایل URDF ربات UR5 یک مفصل ثابت از `base_link` به `base_link_inertia` دارد که یک دوران
به اندازهٔ π حول محور Z است. زنجیرهٔ DH از `base_link_inertia` شروع می‌شود. بنابراین
زنجیرهٔ کامل FK به شکل زیر است:

```text
base_link
   │  fixed: Rz(π)  (UR5_BASE_TRANSFORM)
   ▼
DH base frame (base_link_inertia, same origin as base_link)
   │  A1(q1)
   ▼
frame 1
   │  A2(q2)
   ▼
frame 2
   │  A3(q3)
   ▼
frame 3
   │  A4(q4)
   ▼
frame 4
   │  A5(q5)
   ▼
frame 5
   │  A6(q6)
   ▼
DH frame 6
   │  fixed tool transform (currently identity)
   ▼
tool0
```

اگر `B = UR5_BASE_TRANSFORM` و `A_i(q_i)` تبدیل استاندارد DH مفصل `i` باشد، زنجیرهٔ
تبدیل‌ها چنین است:

```math
T_{base\_tool}(q)
  = B \, A_1(q_1) \, A_2(q_2) \, A_3(q_3) \, A_4(q_4) \, A_5(q_5) \, A_6(q_6) \, T_{tool}
```

ماتریس `UR5_TOOL_TRANSFORM` در حال حاضر ماتریس همانی ۴×۴ است؛ بنابراین انتهای زنجیرهٔ DH
از قبل همان `tool0` است. اگر بعداً یک آفست ابزار فیزیکی اضافه شود، جای آن در
`UR5_TOOL_TRANSFORM` خواهد بود و همین فرمول بدون تغییر معتبر می‌ماند.

فهرست چهارچوب‌هایی که کد برمی‌گرداند عبارت است از:

| اندیس خروجی | معنا |
| --- | --- |
| `frames[0]` | چهارچوب `base_link` در URDF = ماتریس همانی |
| `frames[1]` | پس از `B` و مفصل ۱ |
| `frames[2]` | پس از `B` و مفاصل ۱ تا ۲ |
| … | … |
| `frames[6]` | پس از `B` و مفاصل ۱ تا ۶، سپس تبدیل ابزار |

بنابراین `frames[6]` همان `T_base_tool` است. این‌ها **چهارچوب‌های DH** هستند و لزوماً با
چهارچوب لینک‌های مش بصری در URDF یکسان نیستند. همین چهارچوب‌ها برای سینماتیک و ژاکوبین
استفاده می‌شوند.

---

## ۳. اعتبارسنجی ورودی

تابع `robotics/forward_kinematics/validation.py::validate_joint_angles` تنها بررسی ورودی
را در FK انجام می‌دهد:

1. ورودی را به آرایهٔ NumPy از نوع `float` تبدیل می‌کند.
2. دقیقاً شش مقدار می‌خواهد: شکل `(6,)`.
3. متناهی بودن همهٔ مقادیر را الزامی می‌کند (`NaN` و بی‌نهایت رد می‌شوند).
4. یک کپی از آرایه برمی‌گرداند.

این تابع زوایا را به محدودهٔ مجاز مفاصل در URDF **محدود نمی‌کند**؛ رعایت محدوده‌ها بر عهدهٔ
کنترل‌کننده و URDF است، نه توابع سینماتیک. FK برای هر بردار شش‌تایی با مقادیر متناهی از
نظر ریاضی تعریف شده است.

```python
q = validate_joint_angles(joints)  # shape (6,), dtype float
```

---

## ۴. تبدیل استاندارد دناویت–هارتنبرگ

پارامترهای UR5 از **قرارداد استاندارد (دیستال) DH** استفاده می‌کنند. برای مفصل `i` با
پارامترهای `(a_i, α_i, d_i, θ_i)`:

```math
A_i
= R_z(\theta_i) \, T_z(d_i) \, T_x(a_i) \, R_x(\alpha_i)
```

که در آن:

```math
R_z(\theta)=
\begin{bmatrix}
\cos\theta & -\sin\theta & 0 & 0\\
\sin\theta &  \cos\theta & 0 & 0\\
0 & 0 & 1 & 0\\
0 & 0 & 0 & 1
\end{bmatrix},
\quad
T_z(d)=
\begin{bmatrix}
1 & 0 & 0 & 0\\
0 & 1 & 0 & 0\\
0 & 0 & 1 & d\\
0 & 0 & 0 & 1
\end{bmatrix}
```

```math
T_x(a)=
\begin{bmatrix}
1 & 0 & 0 & a\\
0 & 1 & 0 & 0\\
0 & 0 & 1 & 0\\
0 & 0 & 0 & 1
\end{bmatrix},
\quad
R_x(\alpha)=
\begin{bmatrix}
1 & 0 & 0 & 0\\
0 & \cos\alpha & -\sin\alpha & 0\\
0 & \sin\alpha &  \cos\alpha & 0\\
0 & 0 & 0 & 1
\end{bmatrix}
```

با ضرب این چهار تبدیل در هم، ماتریس صریح زیر به دست می‌آید که در
`robotics/forward_kinematics/dh.py::dh_transform` پیاده‌سازی شده است:

```math
A_i =
\begin{bmatrix}
c_\theta & -s_\theta c_\alpha &  s_\theta s_\alpha & a c_\theta\\
s_\theta &  c_\theta c_\alpha & -c_\theta s_\alpha & a s_\theta\\
0        &  s_\alpha           &  c_\alpha          & d\\
0        &  0                  &  0                 & 1
\end{bmatrix}
```

که در آن `c_θ = cos θ`، `s_θ = sin θ`، `c_α = cos α` و `s_α = sin α` هستند.

جزئیات پیاده‌سازی:

- `dh_transform(a, alpha, d, theta)` متناهی بودن هر چهار ورودی را بررسی می‌کند.
- `joint_transform(joint_index, theta)` سطر `joint_index` را از `UR5_DH_PARAMETERS`
  می‌خواند، بررسی می‌کند که اندیس در بازهٔ `0..5` باشد و سپس `dh_transform` را صدا می‌زند.
- `standard_dh_transform` یک نام مستعار صریح برای `dh_transform` است.

### جدول پارامترهای DH ربات UR5

این مقادیر یک‌بار در `config/robot_config.py::UR5_DH_PARAMETERS` تعریف شده‌اند و در
`robotics/forward_kinematics/parameters.py` بازصادر می‌شوند:

| `i` | مفصل | `a_i` (m) | `α_i` (rad) | `d_i` (m) | `θ_i` |
| --- | --- | --- | --- | --- | --- |
| 1 | `shoulder_pan_joint` | `0.0` | `π/2` | `0.089159` | `q1` |
| 2 | `shoulder_lift_joint` | `-0.425` | `0.0` | `0.0` | `q2` |
| 3 | `elbow_joint` | `-0.39225` | `0.0` | `0.0` | `q3` |
| 4 | `wrist_1_joint` | `0.0` | `π/2` | `0.10915` | `q4` |
| 5 | `wrist_2_joint` | `0.0` | `-π/2` | `0.09465` | `q5` |
| 6 | `wrist_3_joint` | `0.0` | `0.0` | `0.0823` | `q6` |

در کد هر سطر به‌صورت `[a, alpha, d]` ذخیره می‌شود و زاویه هنگام ارزیابی به آن داده می‌شود.

---

## ۵. تبدیل‌های ثابت پایه و ابزار

### تبدیل پایه

مقدار `config/robot_config.py::UR5_BASE_TRANSFORM` برابر است با:

```math
B = R_z(\pi) =
\begin{bmatrix}
-1 & 0 & 0 & 0\\
0 & -1 & 0 & 0\\
0 & 0 & 1 & 0\\
0 & 0 & 0 & 1
\end{bmatrix}
```

این تبدیل، چهارچوب پایهٔ DH را نسبت به چهارچوب `base_link` در URDF دوران می‌دهد. جابه‌جایی
انتقالی ندارد؛ بنابراین مبدأهای `base_link` و چهارچوب پایهٔ DH بر هم منطبق‌اند و محورهای
Z آن‌ها نیز یکی است، در حالی که محورهای X و Y برعکس شده‌اند. به همین دلیل ژاکوبین می‌تواند
از محور Z چهارچوب `frames[0]` (یعنی `base_link`) به‌عنوان محور مفصل اول استفاده کند.

### تبدیل ابزار

مقدار `config/robot_config.py::UR5_TOOL_TRANSFORM` در حال حاضر چنین است:

```math
T_{tool} = I_4
```

زنجیرهٔ DH منتشرشدهٔ UR5 از قبل به همان جهت‌گیری و مبدأ مورد استفادهٔ `tool0` ختم می‌شود؛
بنابراین به آفست اضافه نیازی نیست.

---

## ۶. الگوریتم سینماتیک مستقیم

پیاده‌سازی در `robotics/forward_kinematics/chain.py` به این صورت است:

```python
q = validate_joint_angles(joint_angles)

transform = np.eye(4)              # base_link
frames = [transform.copy()]        # frames[0] = base_link

transform = transform @ UR5_BASE_TRANSFORM

for index in range(6):
    transform = transform @ joint_transform(index, q[index])
    frames.append(transform.copy())

frames[-1] = frames[-1] @ UR5_TOOL_TRANSFORM
```

به‌طور معادل:

```math
F_0 = I_4
```

```math
F_i = B \, A_1(q_1) \cdots A_i(q_i)
\quad (i = 1,\ldots,6)
```

```math
T_{base\_tool} = F_6 \, T_{tool}
```

نکتهٔ مهم این است که `frames[0]` **پیش از** اعمال `B` ذخیره می‌شود و این کار عمدی است:
این چهارچوب نمایندهٔ `base_link` است، یعنی همان چهارچوبی که PyBullet وضعیت ابزار را در آن
گزارش می‌دهد. از آن‌جا که `B` یک دوران خالص حول Z است، استفاده از مبدأ و محور Z چهارچوب
`frames[0]` برای مفصل اول با استفاده از مبدأ و محور Z چهارچوب پایهٔ DH معادل است.

### توابع عمومی

| تابع | فایل | خروجی |
| --- | --- | --- |
| `forward_kinematics_all(q)` | `chain.py` | فهرست هفت چهارچوب ۴×۴ |
| `forward_kinematics_frames(q)` | `chain.py` | نام مستعار `forward_kinematics_all` |
| `forward_kinematics_transform(q)` | `chain.py` | ماتریس نهایی `T_base_tool` به شکل ۴×۴ |
| `forward_kinematics_matrix(q)` | `chain.py` | نام مستعار `forward_kinematics_transform` |
| `forward_kinematics(q)` | `chain.py` | شیء `Pose` (موقعیت + کواترنیون xyzw) |
| `get_end_effector_pose(q)` | `chain.py` | `(position, 3x3 rotation)` |

---

## ۷. استخراج موقعیت و جهت‌گیری

برای تبدیل نهایی

```math
T =
\begin{bmatrix}
R & p\\
0 & 1
\end{bmatrix}
```

موقعیت به‌سادگی برابر است با:

```math
p = T_{0:3,3}
```

و جهت‌گیری همان ماتریس دوران `R = T[:3,:3]` است که به یک کواترنیون واحد تبدیل می‌شود.

### تبدیل ماتریس دوران به کواترنیون `(qx, qy, qz, qw)`

این تبدیل در `robotics/forward_kinematics/rotations.py::rotation_matrix_to_quaternion`
(و به‌طور معادل در `robotics/quaternion.py::from_rotation_matrix`) قرار دارد. با تعریف
`tr = R00 + R11 + R22`، کد از چهار شاخهٔ پایدار عددی استفاده می‌کند و بزرگ‌ترین مؤلفه را
انتخاب می‌نماید تا از تقسیم بر مقدار نزدیک به صفر جلوگیری شود:

**شاخهٔ ۱ — `tr > 0`:**

```math
s = 2\sqrt{tr + 1}, \qquad
w = \frac{s}{4}, \quad
x = \frac{R_{21}-R_{12}}{s}, \quad
y = \frac{R_{02}-R_{20}}{s}, \quad
z = \frac{R_{10}-R_{01}}{s}
```

**شاخهٔ ۲ — `R00 > R11` و `R00 > R22`:**

```math
s = 2\sqrt{\max(0, 1 + R_{00} - R_{11} - R_{22})}
```

```math
x = \frac{s}{4}, \quad
w = \frac{R_{21}-R_{12}}{s}, \quad
y = \frac{R_{01}+R_{10}}{s}, \quad
z = \frac{R_{02}+R_{20}}{s}
```

**شاخهٔ ۳ — `R11 > R22`:**

```math
s = 2\sqrt{\max(0, 1 + R_{11} - R_{00} - R_{22})}
```

```math
y = \frac{s}{4}, \quad
w = \frac{R_{02}-R_{20}}{s}, \quad
x = \frac{R_{01}+R_{10}}{s}, \quad
z = \frac{R_{12}+R_{21}}{s}
```

**شاخهٔ ۴ — در غیر این صورت:**

```math
s = 2\sqrt{\max(0, 1 + R_{22} - R_{00} - R_{11})}
```

```math
z = \frac{s}{4}, \quad
w = \frac{R_{10}-R_{01}}{s}, \quad
x = \frac{R_{02}+R_{20}}{s}, \quad
y = \frac{R_{12}+R_{21}}{s}
```

در پایان کد `q = (x, y, z, w)` را می‌سازد و نرمال‌سازی می‌کند:

```math
q \leftarrow \frac{q}{\lVert q \rVert}
```

کواترنیون `q` و `−q` یک دوران واحد را نمایش می‌دهند. انتخاب شاخه باعث می‌شود بزرگ‌ترین
مؤلفه مثبت باشد تا نتیجه قطعی و تکرارپذیر شود؛ سپس نرمال‌سازی تضمین می‌کند که
`||q|| = 1` باشد.

پیاده‌سازی بررسی می‌کند که `R` یک ماتریس ۳×۳ متناهی و متعامد یکه باشد: `R^T R ≈ I`.

### تبدیل کواترنیون به ماتریس دوران

تبدیل معکوس که هنگام ساخت تبدیل از یک `Pose` استفاده می‌شود، به‌صورت زیر است:

```math
R(q) =
\begin{bmatrix}
1-2(y^2+z^2) & 2(xy-zw)   & 2(xz+yw)\\
2(xy+zw)     & 1-2(x^2+z^2) & 2(yz-xw)\\
2(xz-yw)     & 2(yz+xw)   & 1-2(x^2+y^2)
\end{bmatrix}
```

برای کواترنیون نرمال‌شدهٔ `(x, y, z, w)`. این رابطه در
`robotics/forward_kinematics/rotations.py::quaternion_to_rotation_matrix` و
`robotics/quaternion.py::to_rotation_matrix` پیاده‌سازی شده است.

تابع `pose_from_transform` همچنین بررسی می‌کند که سطر آخر ماتریس برابر `[0, 0, 0, 1]`
باشد.

---

## ۸. ریاضیات مکمل کواترنیون که شبیه‌ساز استفاده می‌کند

خود نتیجهٔ FK فقط به تبدیل ماتریس دوران به کواترنیون نیاز دارد. شبیه‌ساز علاوه بر آن از
`robotics/quaternion.py` برای رسم و مقایسهٔ جهت‌گیری مجری نهایی استفاده می‌کند.

### ضرب همیلتون

برای `q1 = (x1, y1, z1, w1)` و `q2 = (x2, y2, z2, w2)`:

```math
\begin{aligned}
x &= w_1x_2 + x_1w_2 + y_1z_2 - z_1y_2\\
y &= w_1y_2 - x_1z_2 + y_1w_2 + z_1x_2\\
z &= w_1z_2 + x_1y_2 - y_1x_2 + z_1w_2\\
w &= w_1w_2 - x_1x_2 - y_1y_2 - z_1z_2
\end{aligned}
```

### خطای جهت‌گیری

شبیه‌ساز کواترنیون FK را با کواترنیون PyBullet به این صورت مقایسه می‌کند:

```math
q_{rel} = \operatorname{conj}(q_{FK}) \otimes q_{PyBullet}
```

```math
\theta = 2\operatorname{atan2}\left(
    \lVert \operatorname{vec}(q_{rel}) \rVert,
    \lvert w_{rel} \rvert
\right)
```

این رابطه زاویهٔ ژئودزیک را در بازهٔ `[0, π]` برمی‌گرداند. قدر مطلق `w_rel` این واقعیت را
در نظر می‌گیرد که `q` و `−q` یک جهت‌گیری یکسان را نمایش می‌دهند. این تابع در
`robotics/quaternion.py::rotation_distance` پیاده‌سازی شده است.

### دوران یک بردار

برای رسم محورهای X/Y/Z ابزار، شبیه‌ساز بردارهای پایه را با کواترنیون FK دوران می‌دهد. برای
کواترنیون واحد `q = (q_v, w)`:

```math
v' = v + 2 q_v \times (q_v \times v + w v)
```

این رابطه در `robotics/quaternion.py::rotate_vector` قرار دارد.

---

## ۹. ژاکوبین هندسی

ژاکوبین هندسی ۶×۶ سرعت‌های مفاصل را به سرعت خطی و زاویه‌ای مبدأ `tool0` در چهارچوب
`base_link` نگاشت می‌کند:

```math
V = \begin{bmatrix} v_{tool} \\ \omega_{tool} \end{bmatrix}
  = J(q) \, \dot q
```

سه سطر اول `J` سرعت خطی و سه سطر آخر سرعت زاویه‌ای هستند. این تابع در
`robotics/forward_kinematics/jacobian.py::geometric_jacobian` پیاده‌سازی شده است.

با استفاده از `frames = forward_kinematics_all(q)`، برای اندیس مفصل `j = 0..5`:

```math
z_j = R_{j} \, \hat e_z
```

```math
o_j = p_{j}
```

```math
J_{v,j} = z_j \times (o_{tool} - o_j)
```

```math
J_{\omega,j} = z_j
```

در این‌جا `frames[j]` چهارچوب **پیش از** مفصل `j+1` است، زیرا هر مفصل در قرارداد استاندارد
DH حول محور Z چهارچوب قبلی دوران می‌کند. مقدار `o_tool` برابر `frames[6][:3,3]` یعنی
موقعیت نهایی ابزار است.

در کد:

```python
frames = forward_kinematics_all(q)
tool_position = frames[-1][:3, 3]
J = np.zeros((6, 6))

for index in range(6):
    z_axis = frames[index][:3, 2]
    joint_position = frames[index][:3, 3]

    J[:3, index] = np.cross(z_axis, tool_position - joint_position)
    J[3:, index] = z_axis
```

برای مفصل اول، `frames[0]` همان `base_link` است؛ محور Z آن با محور Z چهارچوب پایهٔ DH
یکسان است، چون `UR5_BASE_TRANSFORM` یک دوران حول Z است.

این ژاکوبین در مراحل بعدی برای سینماتیک معکوس استفاده خواهد شد. خود FK از ژاکوبین استفاده
نمی‌کند.

---

## ۱۰. مثال‌های عددی حل‌شده

همهٔ مقادیر زیر با همین پیاده‌سازی محاسبه شده‌اند.

### پیکربندی خانگی (Home)

```text
q_home = (0, -π/2, 0, -π/2, 0, 0)
       ≈ (0.0, -1.570796, 0.0, -1.570796, 0.0, 0.0) rad
```

مبدأ چهارچوب‌ها در `base_link`:

| چهارچوب | x (m) | y (m) | z (m) |
| --- | ---: | ---: | ---: |
| `frames[0]` (`base_link`) | 0.000000 | 0.000000 | 0.000000 |
| `frames[1]` | 0.000000 | 0.000000 | 0.089159 |
| `frames[2]` | 0.000000 | 0.000000 | 0.514159 |
| `frames[3]` | 0.000000 | 0.000000 | 0.906409 |
| `frames[4]` | 0.000000 | 0.109150 | 0.906409 |
| `frames[5]` | 0.000000 | 0.109150 | 1.001059 |
| `frames[6]` (`tool0`) | 0.000000 | 0.191450 | 1.001059 |

تبدیل نهایی:

```math
T_{base\_tool} =
\begin{bmatrix}
1 & 0 & 0 & 0\\
0 & 0 & 1 & 0.191450\\
0 & -1 & 0 & 1.001059\\
0 & 0 & 0 & 1
\end{bmatrix}
```

وضعیت نهایی:

```text
position    = (0.000000, 0.191450, 1.001059) m
orientation = (-0.707107, 0.000000, 0.000000, 0.707107)   # xyzw
```

این جهت‌گیری یک دوران ۹۰ درجه در جهت منفی حول محور X است.

در این پیکربندی خانگی، ژاکوبین رتبهٔ ۳ دارد (بازوی ربات به‌صورت عمودی کشیده است و محورهای
مچ هم‌راستا می‌شوند)؛ بنابراین این پیکربندی برای ژاکوبین ۶ درجهٔ آزادی تکین است. این ویژگی
مربوط به خود پیکربندی است، نه خطای FK. کنترل‌کننده در فضای مفاصل همچنان ربات را به‌طور
عادی حرکت می‌دهد؛ کد سینماتیک معکوس باید این تکینگی را جداگانه مدیریت کند.

### مثال غیرتکین

```text
q = (0.4, -1.1, 0.7, -1.3, 0.9, 0.2) rad
```

```math
T_{base\_tool} =
\begin{bmatrix}
-0.408124 & -0.849230 & -0.335027 & 0.526701\\
 0.660957 & -0.528009 &  0.533238 & 0.396733\\
-0.629739 & -0.003811 &  0.776798 & 0.696797\\
 0 & 0 & 0 & 1
\end{bmatrix}
```

```text
position    = (0.526701, 0.396733, 0.696797) m
orientation = (-0.292868, 0.160715, 0.823549, 0.458439)  # xyzw
```

در این پیکربندی، `geometric_jacobian(q)` رتبهٔ ۶ دارد و `det(J) ≈ -0.054507` است؛ پس
غیرتکین است.

---

## ۱۱. نحوهٔ استفادهٔ شبیه‌ساز از FK

در هر تیک رابط گرافیکی، تابع `simulation/simulator.py::_feedback_text` این مراحل را انجام
می‌دهد:

1. `joints = model.get_joint_positions()` — شش زاویه به ترتیب UR5 و بر حسب رادیان.
2. `fk_pose = forward_kinematics(joints)` — سینماتیک مستقیم تحلیلی.
3. `sim_pose = model.get_tool_pose()` — وضعیت `tool0` از دید PyBullet که با
   `getLinkState(..., computeForwardKinematics=True)` به دست می‌آید.
4. محاسبه و نمایش خطاها:

```math
e_{pos} = \lVert p_{FK} - p_{PyBullet} \rVert_2 \times 1000 \ \text{mm}
```

```math
e_{ori} = \operatorname{degrees}\left(
    2\operatorname{atan2}\left(
        \lVert \operatorname{vec}(q_{rel}) \rVert,
        \lvert w_{rel} \rvert
    \right)
\right)
```

که در آن `q_rel = conj(q_FK) * q_PyBullet`. نوار کناری موقعیت FK، کواترنیون FK و این دو
خطا را نمایش می‌دهد. محورهای ابزار که در نمای ربات رسم می‌شوند از همان کواترنیون FK و از
طریق `robotics.quaternion.rotate_vector` استفاده می‌کنند.

تابع `simulation/robot_model.py::get_tool_pose` موقعیت و جهت‌گیری را در همان چهارچوب
`base_link` و با همان ترتیب `(qx, qy, qz, qw)` برمی‌گرداند؛ بنابراین مقایسه مستقیم است.

> **نکتهٔ اندیس مفاصل در PyBullet:** اندیس‌های مفاصل PyBullet لزوماً با شمارهٔ شش مفصل UR5
> یکسان نیستند. در این URDF، اندیس ۰ مفصل ثابت `base_link-base_link_inertia` است و شش مفصل
> متحرک اندیس‌های ۱ تا ۶ دارند. کلاس `RobotModel` اندیس‌ها را بر اساس نام مفصل پیدا می‌کند
> و `joint_indices` را به ترتیب UR5 ارائه می‌دهد. به‌جای فرض اینکه
> `resetJointState(robot_id, 0..5)` متناظر با شش مفصل UR5 است، از
> `model.set_joint_positions(...)` و `model.get_joint_positions()` استفاده کنید.

---

## ۱۲. بررسی‌های انجام‌شده

بستهٔ FK در برابر وضعیت لینک `tool0` در PyBullet بررسی شده است:

- در پیکربندی خانگی: خطای موقعیت `0.000 mm` و خطای جهت‌گیری `0.00°`.
- در یک پیکربندی غیرخانگی مانند `(0.4, -1.1, 0.7, -1.3, 0.9, 0.2)`: خطای موقعیت
  `0.000 mm` و خطای جهت‌گیری `0.00°` (زمانی که همان وضعیت مفاصل از شبیه‌ساز خوانده شود).
- ماتریس‌های دوران متعامد یکه هستند: `max(|R^T R − I|) ≈ 3×10⁻⁴⁹` در حالت خانگی و
  `≈ 2×10⁻¹⁶` در وضعیت مثال (در حد دقت ممیز شناور).
- کواترنیون‌های FK طول واحد دارند: `||q|| = 1.0`.
- ژاکوبین ۶×۶ رتبهٔ مورد انتظار را دارد: رتبهٔ ۳ در وضعیت خانگی تکین و رتبهٔ ۶ در وضعیت
  مثال غیرتکین.

اختلاف‌های کوچکی که ممکن است هنگام مقایسه برای زوایای درخواستی دلخواه دیده شود، به حرکت
جزئی مفاصل توسط موتورهای کنترل‌شده با موقعیت PyBullet پیش از خواندن وضعیت مربوط است؛ FK
برای زاویه‌هایی که واقعاً از شبیه‌ساز خوانده می‌شوند دقیق است.

---

## ۱۳. نقشهٔ فرمول به کد

| مرحلهٔ ریاضی | فایل | تابع / ثابت |
| --- | --- | --- |
| نام‌های مفاصل UR5، جدول DH، تبدیل‌های پایه و ابزار، محدوده‌ها، پیکربندی خانگی | `config/robot_config.py` | `UR5_JOINT_NAMES`، `UR5_DH_PARAMETERS`، `UR5_BASE_TRANSFORM`، `UR5_TOOL_TRANSFORM`، `UR5_JOINT_LIMITS`، `UR5_HOME_JOINTS` |
| بازصادر کردن پارامترهای مشترک | `robotics/forward_kinematics/parameters.py` | `NUMBER_OF_JOINTS`، `UR5_DH_PARAMETERS`، `UR5_BASE_TRANSFORM`، `UR5_TOOL_TRANSFORM` |
| اعتبارسنجی شش زاویهٔ مفصل متناهی | `robotics/forward_kinematics/validation.py` | `validate_joint_angles` |
| فرمول `A_i = Rz Tz Tx Rx` و ماتریس بسط‌یافته | `robotics/forward_kinematics/dh.py` | `dh_transform`، `joint_transform`، `standard_dh_transform` |
| انباشت چهارچوب‌ها و ساخت `T_base_tool` | `robotics/forward_kinematics/chain.py` | `forward_kinematics_all`، `forward_kinematics_frames`، `forward_kinematics_transform`، `forward_kinematics_matrix` |
| استخراج `Pose` از یک تبدیل | `robotics/forward_kinematics/chain.py` + `rotations.py` | `forward_kinematics`، `pose_from_transform` |
| تبدیل ماتریس دوران ↔ کواترنیون | `robotics/forward_kinematics/rotations.py` | `rotation_matrix_to_quaternion`، `quaternion_to_rotation_matrix` |
| تبدیل `Pose` به ماتریس | `robotics/forward_kinematics/rotations.py` | `transform_from_pose` |
| کمک‌تابع دوران حول محور Z | `robotics/forward_kinematics/rotations.py` | `rotation_z` |
| ژاکوبین هندسی ۶×۶ | `robotics/forward_kinematics/jacobian.py` | `geometric_jacobian` |
| ضرب، نرمال‌سازی، دوران بردار و خطای ژئودزیک کواترنیون | `robotics/quaternion.py` | `multiply`، `normalize`، `from_axis_angle`، `rotate`، `rotate_vector`، `rotation_distance` |
| نوع دادهٔ `Pose` | `teleop_contract.py` | `Pose` |
| خواندن وضعیت ابزار و مفاصل از PyBullet | `simulation/robot_model.py` | `get_joint_positions`، `get_tool_pose`، `joint_indices` |
| مقایسهٔ زندهٔ FK با PyBullet | `simulation/simulator.py` | `_feedback_text` |
| رسم محورهای ابزار از جهت‌گیری FK | `simulation/simulator.py` | `_update_tool_axes` |

---

## ۱۴. گراف فراخوانی

```text
forward_kinematics(q)
└── forward_kinematics_transform(q)
    └── forward_kinematics_all(q)
        ├── validate_joint_angles(q)
        ├── UR5_BASE_TRANSFORM
        ├── joint_transform(0, q[0])
        │   └── dh_transform(a, alpha, d, theta)
        ├── joint_transform(1, q[1])
        ├── ... through joint_transform(5, q[5])
        └── UR5_TOOL_TRANSFORM
    └── pose_from_transform(T)
        └── rotation_matrix_to_quaternion(R)

geometric_jacobian(q)
├── validate_joint_angles(q)
└── forward_kinematics_all(q)
```

---

## ۱۵. فرض‌ها و نقاط توسعه

- پایه در مبدأ URDF ثابت است. اگر پایهٔ ربات جابه‌جا شود، نتیجهٔ FK را از سمت چپ در وضعیت
  پایه ضرب کنید: `T_world_tool = T_world_base @ T_base_tool`. کلاس `RobotModel` بارگذاری
  URDF با پایهٔ غیرهمانی را پشتیبانی می‌کند، اما خود بستهٔ FK در چهارچوب `base_link` بیان
  می‌شود.
- FK محدوده‌های مفاصل را اعمال نمی‌کند و زنجیرهٔ هندسی را برای هر زاویهٔ متناهی ارزیابی
  می‌کند. کنترل‌کننده و URDF محدوده‌های فیزیکی را اعمال می‌کنند.
- در FK دینامیک، گرانش یا پاسخ برخورد وجود ندارد.
- آفست ابزار امروز همانی است. برای پشتیبانی از ابزار نصب‌شده، `UR5_TOOL_TRANSFORM` را با
  تبدیل همگن مناسب جایگزین کنید.
- تکینگی‌های ژاکوبین به پیکربندی وابسته‌اند و خطای FK نیستند. سینماتیک معکوس باید آن‌ها
  را جداگانه تشخیص دهد.

