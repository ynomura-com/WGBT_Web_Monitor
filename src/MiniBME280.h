// SPDX-License-Identifier: MIT
//
// 最小限の BME280 ドライバー(I2C、forced モード)。温度・湿度・気圧を読む。
// 補正計算は Bosch BME280 データシートの倍精度版。
// ライブラリを増やさず、ENV III(M5Unit-ENV)と同時に使えるようにするために自作している。

#pragma once
#include <Arduino.h>
#include <Wire.h>

class MiniBME280 {
public:
  // CHIP ID を読む。0x60 = BME280、0x56/0x57/0x58 = BMP280(湿度なし)、0 = 応答なし
  static uint8_t chipId(TwoWire& w, uint8_t addr) {
    uint8_t id = 0;
    if (!readRegs(w, addr, 0xD0, &id, 1)) return 0;
    return id;
  }

  // BME280 を初期化する。BME280 でなければ false
  bool begin(TwoWire& w, uint8_t addr) {
    _w = &w;
    _addr = addr;
    if (chipId(w, addr) != 0x60) return false;
    writeReg(0xE0, 0xB6);     // ソフトリセット
    delay(10);
    return readCalib();
  }

  // 温度(℃)、湿度(%)、気圧(hPa)を1回測定する。失敗したら false
  bool read(float& t, float& h, float& p) {
    if (!_w) return false;
    if (!writeReg(0xF2, 0x01)) return false;   // 湿度 x1(ctrl_meas より先に書く)
    if (!writeReg(0xF4, 0x25)) return false;   // 温度 x1、気圧 x1、forced モード

    delay(10);                                 // 測定時間は約 8ms
    uint32_t t0 = millis();
    uint8_t st = 0;
    do {
      if (!readRegs(*_w, _addr, 0xF3, &st, 1)) return false;
      if (!(st & 0x08)) break;                 // measuring ビットが落ちたら完了
      delay(2);
    } while (millis() - t0 < 50);

    uint8_t d[8];
    if (!readRegs(*_w, _addr, 0xF7, d, 8)) return false;
    int32_t adcP = ((int32_t)d[0] << 12) | ((int32_t)d[1] << 4) | (d[2] >> 4);
    int32_t adcT = ((int32_t)d[3] << 12) | ((int32_t)d[4] << 4) | (d[5] >> 4);
    int32_t adcH = ((int32_t)d[6] << 8) | d[7];
    if (adcT == 0x80000 || adcH == 0x8000) return false;   // 測定されていない

    // 温度
    double v1 = (adcT / 16384.0 - _T1 / 1024.0) * _T2;
    double v2 = adcT / 131072.0 - _T1 / 8192.0;
    v2 = v2 * v2 * _T3;
    int32_t tFine = (int32_t)(v1 + v2);
    t = (float)((v1 + v2) / 5120.0);

    // 気圧
    v1 = tFine / 2.0 - 64000.0;
    v2 = v1 * v1 * _P6 / 32768.0;
    v2 = v2 + v1 * _P5 * 2.0;
    v2 = v2 / 4.0 + _P4 * 65536.0;
    v1 = (_P3 * v1 * v1 / 524288.0 + _P2 * v1) / 524288.0;
    v1 = (1.0 + v1 / 32768.0) * _P1;
    double pa = 0;
    if (v1 != 0.0) {
      pa = 1048576.0 - adcP;
      pa = (pa - v2 / 4096.0) * 6250.0 / v1;
      v1 = _P9 * pa * pa / 2147483648.0;
      v2 = pa * _P8 / 32768.0;
      pa = pa + (v1 + v2 + _P7) / 16.0;
    }
    p = (float)(pa / 100.0);

    // 湿度
    double hv = tFine - 76800.0;
    hv = (adcH - (_H4 * 64.0 + _H5 / 16384.0 * hv)) *
         (_H2 / 65536.0 * (1.0 + _H6 / 67108864.0 * hv * (1.0 + _H3 / 67108864.0 * hv)));
    hv = hv * (1.0 - _H1 * hv / 524288.0);
    if (hv > 100.0) hv = 100.0;
    if (hv < 0.0) hv = 0.0;
    h = (float)hv;
    return true;
  }

private:
  TwoWire* _w = nullptr;
  uint8_t _addr = 0x76;
  uint16_t _T1 = 0, _P1 = 0;
  int16_t _T2 = 0, _T3 = 0;
  int16_t _P2 = 0, _P3 = 0, _P4 = 0, _P5 = 0, _P6 = 0, _P7 = 0, _P8 = 0, _P9 = 0;
  uint8_t _H1 = 0, _H3 = 0;
  int16_t _H2 = 0, _H4 = 0, _H5 = 0;
  int8_t _H6 = 0;

  static bool readRegs(TwoWire& w, uint8_t addr, uint8_t reg, uint8_t* buf, size_t n) {
    w.beginTransmission(addr);
    w.write(reg);
    if (w.endTransmission(false) != 0) return false;
    if (w.requestFrom((int)addr, (int)n) != (int)n) return false;
    for (size_t i = 0; i < n; i++) buf[i] = w.read();
    return true;
  }

  bool writeReg(uint8_t reg, uint8_t val) {
    _w->beginTransmission(_addr);
    _w->write(reg);
    _w->write(val);
    return _w->endTransmission() == 0;
  }

  bool readCalib() {
    uint8_t a[26], b[7];
    if (!readRegs(*_w, _addr, 0x88, a, 26)) return false;   // 0x88〜0xA1
    if (!readRegs(*_w, _addr, 0xE1, b, 7)) return false;    // 0xE1〜0xE7
    _T1 = (uint16_t)(a[0] | (a[1] << 8));
    _T2 = (int16_t)(a[2] | (a[3] << 8));
    _T3 = (int16_t)(a[4] | (a[5] << 8));
    _P1 = (uint16_t)(a[6] | (a[7] << 8));
    _P2 = (int16_t)(a[8] | (a[9] << 8));
    _P3 = (int16_t)(a[10] | (a[11] << 8));
    _P4 = (int16_t)(a[12] | (a[13] << 8));
    _P5 = (int16_t)(a[14] | (a[15] << 8));
    _P6 = (int16_t)(a[16] | (a[17] << 8));
    _P7 = (int16_t)(a[18] | (a[19] << 8));
    _P8 = (int16_t)(a[20] | (a[21] << 8));
    _P9 = (int16_t)(a[22] | (a[23] << 8));
    _H1 = a[25];
    _H2 = (int16_t)(b[0] | (b[1] << 8));
    _H3 = b[2];
    _H4 = (int16_t)(((int8_t)b[3] << 4) | (b[4] & 0x0F));
    _H5 = (int16_t)(((int8_t)b[5] << 4) | (b[4] >> 4));
    _H6 = (int8_t)b[6];
    return _T1 != 0 && _P1 != 0;                            // 全部0なら読み出し失敗
  }
};
