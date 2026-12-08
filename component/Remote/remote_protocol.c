#include "remote_protocol.h"
#include <stdlib.h>
#include <string.h>
#include <errno.h>

void Remote_Parser_Reset(Remote_Parser_t *parser) { memset(parser, 0, sizeof *parser); }

/* 严格解析整数：不接受小数、NaN、溢出或带额外字符的参数。 */
static bool Remote_Number(const char **text, long minimum, long maximum, long *value) {
    const char *start = *text;
    if (*start == '-') ++start;
    if (*start < '0' || *start > '9') return false;
    char *end;
    errno = 0;
    long number = strtol(*text, &end, 10);
    if (errno || number < minimum || number > maximum) return false;
    *text = end;
    *value = number;
    return true;
}

static Remote_Request_t Remote_Parse(const char *line) {
    Remote_Request_t request = {0};
    long sequence, value;
    if (*line++ != '@' || !Remote_Number(&line, 1, 2147483647L, &sequence) || *line++ != ' ')
        return request;
    request.sequence = (uint32_t)sequence;
    if (!strncmp(line, "GIMBAL ", 7)) {
        line += 7;
        if (!Remote_Number(&line, 0, 1, &value) || *line++ != ' ') return request;
        request.values[0] = (int32_t)value;
        if (!strcmp(line, "STOP")) request.command = REMOTE_GIMBAL_STOP;
        else if (!strcmp(line, "ZERO")) request.command = REMOTE_GIMBAL_ZERO;
        else if (!strcmp(line, "HOME_SET")) request.command = REMOTE_GIMBAL_HOME_SET;
        else {
            Remote_Command_e command;
            uint8_t count;
            if (!strncmp(line, "CONFIG ", 7)) { command = REMOTE_GIMBAL_CONFIG; count = 7; line += 7; }
            else if (!strncmp(line, "TARGET ", 7)) { command = REMOTE_GIMBAL_TARGET; count = 1; line += 7; }
            else if (!strncmp(line, "REL ", 4)) { command = REMOTE_GIMBAL_RELATIVE; count = 1; line += 4; }
            else if (!strncmp(line, "JOG ", 4)) { command = REMOTE_GIMBAL_JOG; count = 2; line += 4; }
            else return request;
            for (uint8_t i = 1; i <= count; ++i) {
                if (!Remote_Number(&line, -3600000, 3600000, &value)) return request;
                request.values[i] = (int32_t)value;
                if (i < count && *line++ != ',') return request;
            }
            if (*line) return request;
            request.command = command;
        }
    }
    else if (!strncmp(line, "TURN_TIME ", 10)) {
        line += 10;
        if (!Remote_Number(&line, 10, 3000, &value) || *line) return request;
        request.command = REMOTE_TURN_TIME;
        request.values[0] = (int32_t)value;
    }
    else if (!strcmp(line, "RESET")) request.command = REMOTE_RESET;
    else if (!strcmp(line, "PING")) request.command = REMOTE_PING;
    else if (!strcmp(line, "STATUS")) request.command = REMOTE_STATUS;
    else if (!strcmp(line, "MODE DEBUG")) { request.command = REMOTE_SET_OPERATING_MODE; request.values[0] = 0; }
    else if (!strcmp(line, "MODE APP")) { request.command = REMOTE_SET_OPERATING_MODE; request.values[0] = 1; }
    else if (!strncmp(line, "BASE ", 5)) {
        line += 5;
        if (!Remote_Number(&line, 1, 2000, &value) || *line) return request;
        request.command = REMOTE_SET_BASE_SPEED;
        request.values[0] = (int32_t)value;
    }
    else if (!strcmp(line, "RUN HOLD")) request.command = REMOTE_RUN_HOLD;
    else if (!strcmp(line, "RUN TRACK")) request.command = REMOTE_RUN_TRACK;
    else if (!strcmp(line, "STOP")) request.command = REMOTE_STOP;
    else if (!strcmp(line, "CAL BLACK")) request.command = REMOTE_BLACK;
    else if (!strcmp(line, "CAL WHITE")) request.command = REMOTE_WHITE;
    else if (!strcmp(line, "ZERO CURRENT")) request.command = REMOTE_ZERO_CURRENT;
    else if (!strcmp(line, "ZERO")) request.command = REMOTE_ZERO;
    else if (!strncmp(line, "TARGET ", 7) || !strncmp(line, "TURN ", 5)) {
        bool turn = line[0] == 'T' && line[1] == 'U';
        line += turn ? 5 : 7;
        long limit = turn ? 180000L : 36000000L;
        if (!Remote_Number(&line, -limit, limit, &value) || *line) return request;
        request.values[0] = (int32_t)value;
        request.command = turn ? REMOTE_TURN : REMOTE_TARGET;
    } else if (!strncmp(line, "TRACK CONFIG3 ", 14)) {
        line += 14;
        for (uint8_t i = 0; i < REMOTE_TRACK_VALUE_COUNT; ++i) {
            if (!Remote_Number(&line, 0, 720000, &value)) return request;
            request.values[i] = (int32_t)value;
            if (i + 1U < REMOTE_TRACK_VALUE_COUNT && *line++ != ',') return request;
        }
        if (*line) return request;
        request.command = REMOTE_TRACK_CONFIG;
    } else if (!strncmp(line, "CONFIG ", 7)) {
        line += 7;
        const char *keys[] = {"base=", ";yaw=", ";akp=", ";aki=", ";akd=", ";skp=", ";ski=", ";skd="};
        const long minimum[] = {0, -36000000L, 0, 0, 0, 0, 0, 0};
        const long maximum[] = {2000, 36000000L, 100000, 20000, 20000, 10000, 50000, 1000};
        for (uint8_t i = 0; i < 8; ++i) {
            size_t length = strlen(keys[i]);
            if (strncmp(line, keys[i], length)) return request;
            line += length;
            if (!Remote_Number(&line, minimum[i], maximum[i], &value)) return request;
            request.values[i] = (int32_t)value;
        }
        /* 旧版8字段同步设置两轮；新版追加完整左轮三参数，禁止部分应用。 */
        for (uint8_t i = 0; i < 3; ++i) request.values[8+i] = request.values[5+i];
        if (*line) {
            const char *left_keys[] = {";lkp=", ";lki=", ";lkd="};
            for (uint8_t i = 0; i < 3; ++i) {
                size_t length = strlen(left_keys[i]);
                if (strncmp(line, left_keys[i], length)) return request;
                line += length;
                if (!Remote_Number(&line, 0, maximum[5+i], &value)) return request;
                request.values[8+i] = (int32_t)value;
            }
        }
        if (*line) return request;
        request.command = REMOTE_CONFIG;
    }
    return request;
}

void Remote_Parser_Input(Remote_Parser_t *parser, const uint8_t *data, size_t size,
                         Remote_Request_Callback callback) {
    if (!parser || !data || !callback) return;
    for (size_t i = 0; i < size; ++i) {
        uint8_t byte = data[i];
        if (byte == '\r' || byte == '\n') {
            if (!parser->discard && parser->size) {
                parser->line[parser->size] = 0;
                Remote_Request_t request = Remote_Parse(parser->line);
                callback(&request);
            }
            Remote_Parser_Reset(parser);
        } else if (byte < 32 || byte > 126 || parser->size >= REMOTE_LINE_SIZE - 1U) {
            parser->discard = true; // 丢弃整行，不执行被截断的命令
        } else if (!parser->discard) parser->line[parser->size++] = (char)byte;
    }
}
