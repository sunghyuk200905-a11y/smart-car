// Pi <-> Arduino 바이너리 프로토콜 (racer/comm/protocol.py 와 동일해야 함)
//
// CMD  (Pi->Ard, 10B): A5 5A | 01 | seq u8 | steer u16 | speed i16 | flags u8 | crc8
//                       서보 조향(F_DIFF 없음): steer = 서보 펄스 us, speed = 목표 속도 mm/s
//                       차동 구동(F_DIFF):      steer = i16 좌우 속도차 d (mm/s) → 왼쪽 = speed - d, 오른쪽 = speed + d
//                       F_RAW: speed(와 차동이면 steer) 가 PWM(-255..255) 직접 (캘리브레이션용)
// FB   (Ard->Pi, 19B): A5 5A | 81 | seq u8 | speed_mms i16 | odom_mm i32 | batt_mv u16
//                       | crc_err u16 | timeouts u16 | flags u8 | overruns u8 | crc8
// CRC-8: poly 0x07, init 0, type 바이트부터 crc 직전까지. 리틀엔디언.
//
// 아두이노 String 은 힙 단편화(2KB RAM)로 장시간 주행 시 멈출 수 있어 사용하지 않는다.
// 고정 크기 버퍼 + 상태머신으로 바이트가 들어오는 대로 파싱(논블로킹).
#pragma once
#include <stdint.h>
#include <string.h>

#define PKT_H0 0xA5
#define PKT_H1 0x5A
#define T_CMD 0x01
#define T_FB 0x81
#define CMD_LEN 10
#define FB_LEN 19
#define F_ENABLE 0x01
#define F_BRAKE 0x02
#define F_RAW 0x04
#define F_DIFF 0x08       // 차동 구동 명령 (펌웨어 DRIVE_DIFF 와 일치해야 함)
// F_BRAKE(0x02) 는 예약됨: 현재 펌웨어는 무시 (정지 = speed 0 → 단락 제동)
#define FB_FAILSAFE 0x01  // 250ms 무수신 → 정지 중
#define FB_ENCODER 0x02   // 엔코더 폐루프 사용 중
#define FB_ENC_FAULT 0x04 // 출력이 있는데 엔코더 펄스 없음 → 모터 차단 (ENABLE 끈 명령으로 해제)
#define FB_DIFF 0x08      // 펌웨어가 차동 구동 모드
#define FB_VBAT 0x10      // 배터리 전압 실측 중 (0 이면 batt = 공칭값)

static inline uint8_t crc8_update(uint8_t c, uint8_t b) {
  c ^= b;
  for (uint8_t i = 0; i < 8; i++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  return c;
}

static inline uint8_t crc8(const uint8_t* p, uint8_t n) {
  uint8_t c = 0;
  while (n--) c = crc8_update(c, *p++);
  return c;
}

struct Cmd {
  uint8_t seq;
  uint16_t steer_us;
  int16_t speed;
  uint8_t flags;
};

// 바이트 단위 상태머신 파서. feed() 가 true 면 cmd 완성.
struct CmdParser {
  uint8_t buf[CMD_LEN];
  uint8_t n = 0;
  uint16_t crc_errors = 0;

  bool feed(uint8_t b, Cmd& out) {
    if (n == 0) {
      if (b == PKT_H0) buf[n++] = b;
      return false;
    }
    if (n == 1) {
      if (b == PKT_H1) buf[n++] = b;
      else n = (b == PKT_H0) ? 1 : 0;
      return false;
    }
    buf[n++] = b;
    if (n == 3 && b != T_CMD) { n = 0; return false; }
    if (n < CMD_LEN) return false;
    n = 0;
    if (crc8(buf + 2, CMD_LEN - 3) != buf[CMD_LEN - 1]) { crc_errors++; return false; }
    out.seq = buf[3];
    out.steer_us = (uint16_t)buf[4] | ((uint16_t)buf[5] << 8);
    out.speed = (int16_t)((uint16_t)buf[6] | ((uint16_t)buf[7] << 8));
    out.flags = buf[8];
    return true;
  }
};

static inline void put16(uint8_t* p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
static inline void put32(uint8_t* p, uint32_t v) { for (uint8_t i = 0; i < 4; i++) p[i] = (v >> (8 * i)) & 0xFF; }

static inline void build_fb(uint8_t* p, uint8_t seq, int16_t speed_mms, int32_t odom_mm, uint16_t batt_mv,
                            uint16_t crc_err, uint16_t timeouts, uint8_t flags, uint8_t overruns) {
  p[0] = PKT_H0; p[1] = PKT_H1; p[2] = T_FB; p[3] = seq;
  put16(p + 4, (uint16_t)speed_mms);
  put32(p + 6, (uint32_t)odom_mm);
  put16(p + 10, batt_mv);
  put16(p + 12, crc_err);
  put16(p + 14, timeouts);
  p[16] = flags; p[17] = overruns;
  p[18] = crc8(p + 2, FB_LEN - 3);
}
