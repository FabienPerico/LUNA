#include "../inc/stationdrv.h"

#include "rclcpp/rclcpp.hpp"
#include <std_msgs/msg/string.hpp>

using std_msgs::msg::String;

class StationPublisher : public rclcpp::Node, public StationDrv
{
  public:
    StationPublisher() : Node("uwb_station"), StationDrv()
    {
        pub_uwb_status = this->create_publisher<String>("/uwb/status", 10);
    }

    void run() override {

        auto status = String();

        while(1)
        {
            if(read(m_socket, &this->frame, 64)>0) {

                if (handle_measurement_frame() == -1) {
                    status.data = "MODULE_ERROR";
                    pub_uwb_status->publish(status);
                    qDebug() << "MODULE ERROR.";
                }
                else {
                    status.data = "AVAILABLE";
                    pub_uwb_status->publish(status);
                }
            }
            else {
                status.data = "CAN_ERROR";
                pub_uwb_status->publish(status);
                qDebug() << "CAN is empty";
            }
        }
    }

    rclcpp::Publisher<String>::SharedPtr pub_uwb_status;
};


int main(int argc, char *argv[])
{
    QCoreApplication a(argc, argv);
    rclcpp::init(argc, argv);

    auto station_pub = std::make_shared<StationPublisher>();

    while (1) {
        station_pub->start();

        for(uint8_t i=0;i<3;i++) {
            station_pub->reset(0x7B1+i);
        }
        delay(1000);

        for(uint8_t i=0;i<3;i++) {
            station_pub->enable_uwb(0x7B1+i);
        }
        delay(100);
        for(uint8_t i=0;i<3;i++) {
            station_pub->req_clock_sync(0x7B1+i);
        }
        delay(100);
        for(uint8_t i=0;i<3;i++) {
            station_pub->set_master_clck(0x7B1+i);
        }
        delay(100);
        for(uint8_t i=0;i<3;i++) {
            station_pub->write_uwb_settings(0x7B1+i);
        }
        delay(100);

        SessionParam anchor1;
        anchor1.ranging_mode = 0x01;
        anchor1.response_index = 0x00;
        anchor1.HostT0[0] = 0x00;
        anchor1.HostT0[1] = 0x00;
        anchor1.HostT0[2] = 0x00;
        anchor1.HostT0[3] = 0x00;
        anchor1.HostT0[4] = 0x00;
        anchor1.HostT0[5] = 0x01;
        anchor1.HostT0[6] = 0x24;
        anchor1.HostT0[7] = 0xF8;
        SessionParam anchor2;
        anchor2.ranging_mode = 0x01;
        anchor2.response_index = 0x01;
        anchor2.HostT0[0] = 0x00;
        anchor2.HostT0[1] = 0x00;
        anchor2.HostT0[2] = 0x00;
        anchor2.HostT0[3] = 0x00;
        anchor2.HostT0[4] = 0x00;
        anchor2.HostT0[5] = 0x01;
        anchor2.HostT0[6] = 0x24;
        anchor2.HostT0[7] = 0xF8;
        SessionParam anchor3;
        anchor3.ranging_mode = 0x01;
        anchor3.response_index = 0x02;
        anchor3.HostT0[0] = 0x00;
        anchor3.HostT0[1] = 0x00;
        anchor3.HostT0[2] = 0x00;
        anchor3.HostT0[3] = 0x00;
        anchor3.HostT0[4] = 0x00;
        anchor3.HostT0[5] = 0x01;
        anchor3.HostT0[6] = 0x24;
        anchor3.HostT0[7] = 0xF8;

        station_pub->start_session(0x7B1, anchor1);
        station_pub->start_session(0x7B2, anchor2);
        station_pub->start_session(0x7B3, anchor3);

        bool reset_main = false;
        while (reset_main == false) {
            delay(3000);
        }
    }

    rclcpp::spin(station_pub);
    rclcpp::shutdown();

    return a.exec();
}
