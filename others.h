#ifndef _OTHERS_H
#define _OTHERS_H
#include <iconv.h>
#include <string.h>
#include <regex>
#include <string>
using namespace std;
int utf8_to_gb2312(const char *inbuf, char *outbuf, size_t outbufsize);

string extractSN(const string &xml);
string extractCmdType(const char* xmlBody);

#endif
