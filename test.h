#ifndef TEST_H
#define TEST_H
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <syslog.h>
#include <dirent.h>
#include <sys/time.h>
#include <sys/socket.h>
#include <netinet/tcp.h>
#include <sys/ioctl.h>
#include "decode.h"
#define PS_HDR_LEN 14
#define SYS_HDR_LEN 18
#define PSM_HDR_LEN 24
#define PES_HDR_LEN 19
#define RTP_HDR_LEN 12
#define RTP_VERSION 2
#define RTP_MAX_PACKET_BUFF 1400
#define PS_PES_PAYLOAD_SIZE 65522
struct bits_buffer_s
{
    unsigned char *p_data; // 指向存储数据的字节数组
    unsigned char i_mask;  // 当前字节内的位掩码（如 0x80 = 10000000b)
    int i_size;
    int i_data; // 当前操作的字节索引
};
struct Data_Info_s
{

    uint64_t s64CurPts;

    int IFrame;

    uint16_t u16CSeq;

    uint32_t u32Ssrc;

    char szBuff[RTP_MAX_PACKET_BUFF];
};
#include <string>

int gb28181_make_rtp_header(char *pData, int marker_flag, unsigned short cseq, long long curpts, unsigned int ssrc);

int gb28181_make_pes_header(char *pData, int stream_id, int payload_len, unsigned long long pts, unsigned long long dts);
int gb28181_make_psm_header(char *pData);
int gb28181_make_sys_header(char *pData);
int gb28181_send_rtp_pack(char *databuff, int nDataLen, int mark_flag, Data_Info_s *pPacker, const char *__cp, uint16_t __hostshort, int udp_socket);
int gb28181_make_ps_header(char *pData, unsigned long long s64Scr);
int SendDataBuff(char *buff, int size, const char *__cp, uint16_t __hostshort, int udp_socket);
int findStartCode(char *buf, int zeros_in_startcode);
int gb28181_streampackageForH264(char *pData, int nFrameLen, struct Data_Info_s *pPacker, int stream_type, const char *__cp, uint16_t __hostshort, int udp_socket);
int gb28181_streampackageForH264_first(std::vector<H264Frame> data, struct Data_Info_s *pPacker, int stream_type, const char *__cp, uint16_t __hostshort, int udp_socket);
#endif