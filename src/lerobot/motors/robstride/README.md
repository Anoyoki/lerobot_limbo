# RobStride MIT 参数修正

本驱动使用 CAN2.0 的 11 位 MIT 标准帧。下表以灵足官方 261023 版中文手册的「指令 3：电机 MIT 动态参数」和「应答指令 1」为依据。角度、速度和力矩范围用于控制帧编码和反馈帧解码。增益范围用于控制帧编码。

| 型号 | 代码枚举 | 角度（rad） | 速度（rad/s） | 力矩（N·m） | Kp | Kd | 官方手册 |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| RS00 | `O0` | ±12.57 | ±33 | ±14 | 0–500 | 0–5 | [MIT 指令，第 54 页](https://raw.githubusercontent.com/RobStride/Product_Information/main/%E4%BA%A7%E5%93%81%E8%B5%84%E6%96%99/CAN2.0/RS00/RS00%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E%E4%B9%A6261023.pdf#page=54) |
| RS01 | `O1` | ±12.57 | ±44 | ±17 | 0–500 | 0–5 | [MIT 指令，第 56 页](https://raw.githubusercontent.com/RobStride/Product_Information/main/%E4%BA%A7%E5%93%81%E8%B5%84%E6%96%99/CAN2.0/RS01/RS01%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E%E4%B9%A6261023.pdf#page=56) |
| RS02 | `O2` | ±12.57 | ±44 | ±17 | 0–500 | 0–5 | [MIT 指令，第 53 页](https://raw.githubusercontent.com/RobStride/Product_Information/main/%E4%BA%A7%E5%93%81%E8%B5%84%E6%96%99/CAN2.0/RS02/RS02%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E%E4%B9%A6261023.pdf#page=53) |
| RS03 | `O3` | ±12.57 | ±20 | ±60 | 0–5000 | 0–100 | [MIT 指令，第 54 页](https://raw.githubusercontent.com/RobStride/Product_Information/main/%E4%BA%A7%E5%93%81%E8%B5%84%E6%96%99/CAN2.0/RS03/RS03%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E%E4%B9%A6261023.pdf#page=54) |
| RS04 | `O4` | ±12.57 | ±15 | ±120 | 0–5000 | 0–100 | [MIT 指令，第 57 页](https://raw.githubusercontent.com/RobStride/Product_Information/main/%E4%BA%A7%E5%93%81%E8%B5%84%E6%96%99/CAN2.0/RS04/RS04%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E%E4%B9%A6261023.pdf#page=57) |
| RS05 | `O5` | ±12.57 | ±50 | ±5.5 | 0–500 | 0–5 | [MIT 指令，第 54 页](https://raw.githubusercontent.com/RobStride/Product_Information/main/%E4%BA%A7%E5%93%81%E8%B5%84%E6%96%99/CAN2.0/RS05/RS05%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E%E4%B9%A6261023.pdf#page=54) |
| EL05 | `ELO5` | ±12.57 | ±50 | ±6 | 0–500 | 0–5 | [MIT 指令，第 53 页](https://raw.githubusercontent.com/RobStride/Product_Information/main/%E4%BA%A7%E5%93%81%E8%B5%84%E6%96%99/CAN2.0/EL05/EL05%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E%E4%B9%A6261023.pdf#page=53) |
| RS06 | `O6` | ±12.57 | ±50 | ±36 | 0–5000 | 0–100 | [MIT 指令，第 55 页](https://raw.githubusercontent.com/RobStride/Product_Information/main/%E4%BA%A7%E5%93%81%E8%B5%84%E6%96%99/CAN2.0/RS06/RS06%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E%E4%B9%A6261023.pdf#page=55) |

## 本次改动

- [参数表](tables.py)将 RS02 的速度上限从 33 改为 44 rad/s，力矩上限从 20 改为 17 N·m。
- RS03 的速度上限从 33 改为 20 rad/s，RS04 从 33 改为 15 rad/s。
- RS06 的角度上限从 112.5 改为 12.57 rad。
- [MIT 编码](robstride.py)按型号选择 Kp/Kd 量程。RS03、RS04 和 RS06 使用 0–5000 / 0–100，其余型号使用 0–500 / 0–5。
- RS02 的通信类型 1 章节将角度写为 ±4π，MIT 章节写为 ±12.57 rad，代码采用 MIT 章节的值。

## 验证

三个 Python 文件通过语法编译。对八种型号离线验证了参数表、模拟反馈的正负满量程解码，以及 MIT 控制帧的增益半量程和满量程编码。实机通信待验证。
