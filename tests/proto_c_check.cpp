// 호스트 g++ 로 arduino/rc_racer/protocol.h 를 컴파일해 Python 구현과 바이트 단위 호환 확인
#include <cstdio>
#include <cstdlib>
#include "../arduino/rc_racer/protocol.h"

int main(int argc, char** argv) {
  // 1) stdin 의 CMD 패킷(hex) 파싱 결과 출력
  unsigned v;
  CmdParser p;
  Cmd c;
  while (scanf("%2x", &v) == 1) {
    if (p.feed((uint8_t)v, c)) printf("CMD %u %u %d %u\n", c.seq, c.steer_us, c.speed, c.flags);
  }
  printf("CRCERR %u\n", p.crc_errors);
  // 2) FB 패킷 생성
  uint8_t fb[FB_LEN];
  build_fb(fb, 7, -1234, 123456, 7400, 3, 2, FB_ENCODER, 1);
  printf("FB ");
  for (int i = 0; i < FB_LEN; i++) printf("%02x", fb[i]);
  printf("\n");
  return 0;
}
