#ifndef VOICE_BROADCAST_H_
#define VOICE_BROADCAST_H_

/*
 * 语音播报模块：用于斑马线检测触发播报
 * 协议：I2C 写 0x6E 寄存器，发送 2 字节 {0xFF, 0x11}
 * 播报内容："人行道前停车礼让行人"
 */

void VoiceBroadcastInit(void);
void PlayCrosswalkYieldVoice(void);

#endif
