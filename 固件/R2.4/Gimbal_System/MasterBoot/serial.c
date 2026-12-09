#include "serial.h"
#include "fw_serial.h"

bool master_boot_app(boot_session_t* session, bool soft_reset, uint32_t cookie)
{
    boot_open(session, MASTER_NODE);
    return session->state == FW_COMMITTED && !(soft_reset && cookie == MASTER_ENTER_BOOT);
}

bool master_boot_line(boot_session_t* session, const char* line, char reply[24])
{
    bus_frame_t req, rsp;
    if(!strcmp(line, "fw master"))
    {
        memcpy(reply, "FW MASTER READY\r\n", sizeof("FW MASTER READY\r\n"));
        return false;
    }
    req.id = FW_REQ_ID + MASTER_NODE;
    if(!fw_decode(line, MASTER_NODE, req.data) || !boot_request(session, MASTER_NODE, &req, &rsp))
    {
        memcpy(reply, "FW ERROR SYNTAX\r\n", sizeof("FW ERROR SYNTAX\r\n"));
        return false;
    }
    fw_encode(reply, MASTER_NODE, rsp.data);
    return req.data[0] == FW_BOOT && rsp.data[1] == FW_OK;
}
