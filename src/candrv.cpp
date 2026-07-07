#include "../inc/stationdrv.h"
#include <cstdio>
#include <cstring>

void delay(int time)
{
    QTime dieTime= QTime::currentTime().addMSecs(time);
    while (QTime::currentTime() < dieTime)
        QCoreApplication::processEvents(QEventLoop::AllEvents, 100);
}

StationDrv::StationDrv()
{
    qDebug() << "Station UWB - init";

    m_socket = 0;
    if ((m_socket = socket(PF_CAN, SOCK_RAW, CAN_RAW)) < 0) {
        perror("Socket");
    }

    struct ifreq ifr;
    strcpy(ifr.ifr_name, "can0" );
    ioctl(m_socket, SIOCGIFINDEX, &ifr);

    struct sockaddr_can addr;
    memset(&addr, 0, sizeof(addr));
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(m_socket, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("Bind");
    }
    int can_frame_enable = 1;
    setsockopt(m_socket, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &can_frame_enable, sizeof(can_frame_enable));

    timer_300ms = new QTimer(this);
    connect(timer_300ms, SIGNAL(timeout()), this, SLOT(send_wakeup()));
    timer_300ms->start(300);
}

StationDrv::~StationDrv()
{
    close(m_socket);
}


void StationDrv::run()
{
    while(1)
    {
        if(read(m_socket, &frame, 64)>0)
        {
            handle_measurement_frame();
        }
    }
}

/******************************** TRAME CAN STANDARD *********************************/
void StationDrv::send_wakeup()
{
    unsigned char data0[8] ={0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x00};
    struct can_frame frame;

    frame.can_id = 768;
    frame.can_dlc = 8;
    memcpy(frame.data , data0, 8);
    if (write(m_socket, &frame, sizeof(struct can_frame)) != sizeof(struct can_frame)) {
        perror("Error sending wakeup frame");
    }
}

/******************************** TRAMES FD CAN (reprises à l'identique du robot,
 * même protocole/module UWB des deux côtés) ***************************************/
void StationDrv::send_config_frame()
{
    qDebug() << "Sending hardware config frame";
    unsigned char data0[8] ={0x12, 0x40, 0xFE, 0x01, 0x00, 0x02, 0x00, 0x00};
    struct canfd_frame frame;
    frame.can_id = 0x080;
    frame.len = 8;
    memcpy(frame.data , data0, 8);
    if (write(m_socket, &frame, sizeof(struct canfd_frame)) != sizeof(struct canfd_frame)) {
        perror("Error sending hardware config frame");
    }
}

void StationDrv::get_uc_version(int id)
{
    qDebug() << "Sending get version frame";
    unsigned char data0[8] ={0x02, 0xBA, 0x10, 0xCC, 0xCC, 0xCC, 0xCC, 0xCC};
    struct canfd_frame frame;
    frame.can_id = (canid_t)id;
    frame.len = 8;
    memcpy(frame.data , data0, 8);
    if (write(m_socket, &frame, sizeof(struct canfd_frame)) != sizeof(struct canfd_frame)) {
        perror("Error sending get version frame");
    }
}

void StationDrv::reset(int id)
{
    qDebug() << "Sending reset frame";
    unsigned char data0[8] ={0x03, 0xBA, 0x11, 0x07, 0xCC, 0xCC, 0xCC, 0xCC};
    struct canfd_frame frame;
    frame.can_id = (canid_t)id;
    frame.len = 8;
    memcpy(frame.data , data0, 8);
    if (write(m_socket, &frame, sizeof(struct canfd_frame)) != sizeof(struct canfd_frame)) {
        perror("Error sending reset frame");
    }
}

void StationDrv::enable_uwb(int id)
{
    qDebug() << "Sending enable UWB response frame";
    unsigned char data0[8] ={0x03, 0xBA, 0x01, 0x01, 0xCC, 0xCC, 0xCC, 0xCC};
    struct canfd_frame frame;
    frame.can_id = (canid_t)id;
    frame.len = 8;
    memcpy(frame.data , data0, 8);
    if (write(m_socket, &frame, sizeof(struct canfd_frame)) != sizeof(struct canfd_frame)) {
        perror("Error sending enable UWB response frame");
    }
}

void StationDrv::get_uwb_version(int id)
{
    qDebug() << "Sending get UWB version frame";
    unsigned char data0[8] ={0x04, 0xBA, 0x02, 0x00, 0x70, 0xCC, 0xCC, 0xCC};
    struct canfd_frame frame;
    frame.can_id = (canid_t)id;
    frame.len = 8;
    memcpy(frame.data , data0, 8);
    if (write(m_socket, &frame, sizeof(struct canfd_frame)) != sizeof(struct canfd_frame)) {
        perror("Error sending get UWB version frame");
    }
}

void StationDrv::req_clock_sync(int id)
{
    qDebug() << "Require clock synchronisation";
    unsigned char data0[8] ={0x04, 0xBA, 0x02, 0x00, 0x4D, 0xCC, 0xCC, 0xCC};
    struct canfd_frame frame;
    frame.can_id = (canid_t)id;
    frame.len = 8;
    memcpy(frame.data , data0, 8);
    if (write(m_socket, &frame, sizeof(struct canfd_frame)) != sizeof(struct canfd_frame)) {
        perror("Error sending enable UWB response frame");
    }
}

void StationDrv::set_master_clck(int id)
{
    qDebug() << "Set master clock";
    unsigned char data0[16] ={0x00, 0x0C, 0xBA, 0x02, 0x00, 0x4E, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xCC, 0xCC};
    struct canfd_frame frame;
    frame.can_id = (canid_t)id;
    frame.len = 16;
    memcpy(frame.data , data0, 16);
    if (write(m_socket, &frame, sizeof(struct canfd_frame)) != sizeof(struct canfd_frame)) {
        perror("Error sending enable UWB response frame");
    }
}

void StationDrv::write_uwb_settings(int id)
{
    qDebug() << "Sending uwb_settings frame";
    unsigned char data0[8] ={0x06, 0xBA, 0x02, 0x00, 0x74, 0x02, 0x00, 0xCC};
    struct canfd_frame frame;
    frame.can_id = (canid_t)id;
    frame.len = 8;
    memcpy(frame.data , data0, 8);
    if (write(m_socket, &frame, sizeof(struct canfd_frame)) != sizeof(struct canfd_frame)) {
        perror("Error sending reset frame");
    }
}

void StationDrv::start_session(int id, SessionParam session)
{
    struct canfd_frame frame;
    unsigned char data0[32] = {0};
    unsigned char data1[32] = {0};
    unsigned char data2[32] = {0};
    unsigned char data3[32] = {0};
    unsigned char data4[24] = {0};
    qDebug() << "Starting session (ANCHOR_SP - station)";
    frame.can_id = (canid_t)id;

    data0[0] = 0x10;
    data0[1] = 0x84;
    data0[2] = 0xBA;
    data0[3] = 0x02;
    data0[4] = 0x00;
    data0[5] = 0x40;
    data0[6] = session.session_index;
    data0[7] = session.session_priority;
    data0[8] = session.ranging_mode;
    data0[9] = session.uwb_channel;
    for(uint8_t tab_idx=10, idx=1;tab_idx<12;tab_idx++, idx--)
        data0[tab_idx]=session.reserved[idx];
    for(uint8_t tab_idx=12, idx=3;tab_idx<16;tab_idx++, idx--)
        data0[tab_idx]=session.session_identifier[idx];
    for(uint8_t tab_idx=16, idx=3;tab_idx<20;tab_idx++, idx--)
        data0[tab_idx]=session.hopping_key[idx];
    data0[20]=session.num_chaps_per_slot;
    data0[21]=session.num_slots_per_round;
    for(uint8_t tab_idx=22, idx=1;tab_idx<24;tab_idx++, idx--)
        data0[tab_idx]=session.num_round_per_block[idx];
    data0[24]=session.response_num;
    data0[25]=session.response_index;
    data0[26]=session.code_index;
    for(uint8_t tab_idx=27, sec_idx=5;tab_idx<32;tab_idx++, sec_idx--)
        data0[tab_idx]=session.security_container[sec_idx];

    data1[0] = 0x21;
    for(uint8_t tab_idx=1, sec_idx=37;tab_idx<32;tab_idx++, sec_idx--)
        data1[tab_idx]=session.security_container[sec_idx];

    data2[0]=0x22;
    for(uint8_t tab_idx=1, sec_idx=68;tab_idx<32;tab_idx++, sec_idx--)
        data2[tab_idx]=session.security_container[sec_idx];

    data3[0]=0x23;
    for(uint8_t tab_idx=1, sec_idx=78;tab_idx<13;tab_idx++, sec_idx--)
        data3[tab_idx]=session.security_container[sec_idx];
    for(uint8_t tab_idx=13, idx=1;tab_idx<15;tab_idx++, idx--)
        data3[tab_idx]=session.max_block_num[idx];
    for(uint8_t tab_idx=15, idx=7;tab_idx<23;tab_idx++, idx--)
        data3[tab_idx]=session.HostT0[idx];
    data3[23]=session.window_Th;
    for(uint8_t tab_idx=24, idx=1;tab_idx<26;tab_idx++, idx--)
        data3[tab_idx]=session.app_add[idx];
    data3[26]=session.app_ppm;
    for(uint8_t tab_idx=27, idx=3;tab_idx<31;tab_idx++, idx--)
        data3[tab_idx]=session.initial_pre[idx];
    for(uint8_t tab_idx=31, idx=3;tab_idx<32;tab_idx++, idx--)
        data3[tab_idx]=session.initial_post[idx];

    data4[0]=0x24;
    for(uint8_t tab_idx=1, idx=2;tab_idx<3;tab_idx++, idx--)
        data4[tab_idx]=session.initial_post[idx];
    data4[4]=session.antenna_div;
    data4[5]=session.hopping_mode;
    data4[6]=session.hopping_sequence;
    data4[7]=session.pulse_shape_combo;
    for(uint8_t tab_idx=8, idx=1;tab_idx<10;tab_idx++, idx--)
        data4[tab_idx]=session.uwb_config_id[idx];
    for(uint8_t tab_idx=10, idx=0;tab_idx<24;tab_idx++, idx++)
        data4[tab_idx]=0xCC;

    frame.len = 32;
    memcpy(frame.data , data0, frame.len);
    if (write(m_socket, &frame, sizeof(struct canfd_frame)) != sizeof(struct canfd_frame)) { perror("Write"); }
    delay(100);
    memcpy(frame.data , data1, frame.len);
    if (write(m_socket, &frame, sizeof(struct canfd_frame)) != sizeof(struct canfd_frame)) { perror("Write"); }
    delay(100);
    memcpy(frame.data , data2, frame.len);
    if (write(m_socket, &frame, sizeof(struct canfd_frame)) != sizeof(struct canfd_frame)) { perror("Write"); }
    delay(100);
    memcpy(frame.data , data3, frame.len);
    if (write(m_socket, &frame, sizeof(struct canfd_frame)) != sizeof(struct canfd_frame)) { perror("Write"); }
    frame.len = 24;
    delay(100);
    memcpy(frame.data , data4, frame.len);
    if (write(m_socket, &frame, sizeof(struct canfd_frame)) != sizeof(struct canfd_frame)) { perror("Write"); }
}


int StationDrv::handle_measurement_frame()
{
    if (this->frame.data[5] == 0x45) { // message 45 : résultat de mesure
        if (this->frame.data[8] == 0) { // pas d'erreur
            uint8_t antenna_id = this->frame.data[20];

            switch (this->frame.can_id)
            {
                case 0x7F1:
                case 0x7F2:
                case 0x7F3:
                    send_masked_distance_frame(this->frame.can_id, antenna_id);
                    break;
                default:
                    qDebug() << "unknown frame ID";
                    break;
            }
        }
        else {
            qDebug() << "Error [" << this->frame.data[8] << "] in frame";
            return -1;
        }
    }
    return 0;
}


void StationDrv::send_masked_distance_frame(canid_t id, uint8_t antenna_id)
{
    struct canfd_frame out_frame;
    memset(&out_frame, 0, sizeof(out_frame));

    out_frame.can_id = id;
    out_frame.len = 32;

    memcpy(out_frame.data, this->frame.data, out_frame.len);


    out_frame.data[18] = 0xFF;
    out_frame.data[19] = 0xFF;
    out_frame.data[20] = antenna_id;

    if (write(m_socket, &out_frame, sizeof(struct canfd_frame)) != sizeof(struct canfd_frame)) {
        perror("Error sending masked distance frame");
    }
}