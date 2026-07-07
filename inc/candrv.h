#ifndef STATIONDRV_H
#define STATIONDRV_H

#include <QCoreApplication>
#include <QString>
#include <QTextStream>
#include <QDebug>
#include <QFile>
#include <QVariant>
#include <QThread>
#include <QTimer>
#include <QTime>
#include <QDir>
#include <QDateTime>
#include <QObject>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <fstream>

#include <libgen.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>

#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/types.h>

#include <linux/can.h>
#include <linux/can/raw.h>

struct SessionParam {
    uint8_t session_index=0x00;
    uint8_t session_priority=0x00;
    uint8_t ranging_mode;
    uint8_t uwb_channel=0x01;
    uint8_t reserved[2]={0xFF, 0xFF};
    uint8_t session_identifier[4]={0x12, 0x34, 0x56, 0x78};
    uint8_t hopping_key[4]={0x45, 0x46, 0x47, 0x48};
    uint8_t num_chaps_per_slot=0x0C;
    uint8_t num_slots_per_round=0x07;
    uint8_t num_round_per_block[2]={0, 4};
    uint8_t response_num=0x02;
    uint8_t response_index;
    uint8_t code_index=0x00;
    uint8_t security_container[79]={0};
    uint8_t max_block_num[2]={0xFF, 0xFF};
    uint8_t HostT0[8]={0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00};
    uint8_t window_Th=50;
    uint8_t app_add[2]={0x00, 0x00};
    uint8_t app_ppm=100;
    uint8_t initial_pre[4]={0x00,0x00,0x03,0xE8};
    uint8_t initial_post[4]={0x00,0x00,0xBF,0x68};
    uint8_t antenna_div=0x00;
    uint8_t hopping_mode=0x00;
    uint8_t hopping_sequence=0x00;
    uint8_t pulse_shape_combo=0x00;
    uint8_t uwb_config_id[2]={0x00};
};

// Delay en millisecondes (identique à candrv)
void delay(int time);

class StationDrv : public QThread
{
    Q_OBJECT

public:
    StationDrv();
    ~StationDrv() override;

public slots:
    /// Trame de réveil, à envoyer toutes les 300ms sur le bus CAN
    void send_wakeup();
    /// Trame de config matérielle, à utiliser après connexion d'un module à un "faisceau"
    void send_config_frame();
    void get_uc_version(int);
    /// Reset du module UWB
    void reset(int);
    /// Active le module UWB
    void enable_uwb(int);
    /// Demande la version du module UWB
    void get_uwb_version(int);
    /// Demande une synchronisation d'horloge
    void req_clock_sync(int);
    /// Fixe l'horloge maître
    void set_master_clck(int);
    /// Démarre une session en tant que répondeur (ANCHOR_SP)
    void start_session(int, SessionParam);
    /// Désactive le duty cycle
    void write_uwb_settings(int);


    int handle_measurement_frame();

public:
    int m_socket;

    QTimer *timer_300ms;

protected:
    virtual void run();


    void send_masked_distance_frame(canid_t id, uint8_t antenna_id);

    canfd_frame frame;
};

#endif // STATIONDRV_H