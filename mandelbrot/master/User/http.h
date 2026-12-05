#ifndef __HTTP_H
#define __HTTP_H

#include <stdint.h>

#define HTTP_PORT 80

void Http_Init(void);
int  Http_SockInt(uint8_t id, uint8_t intstat);
void Http_Task(void);

#endif
