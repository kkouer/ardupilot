#pragma once

#include "AP_Proximity_config.h"

#if AP_PROXIMITY_RPLIDARS3UDP_ENABLED

#include "AP_Proximity_RPLidarA2.h"
#include <AP_Networking/AP_Networking_address.h>
#include <AP_HAL/utility/RingBuffer.h>

class SocketAPM;

/*
 * Slamtec RPLIDAR S3M1-R2E（以太网）避障后端。
 *
 * 雷达在 UDP 上使用与串口 S3 相同的 RPLIDAR 请求/应答字节。本类只替换传输：
 * 每条命令一个数据报，应答拼进字节流后交给 AP_Proximity_RPLidarA2 的
 * Dense Express 解析（应答类型 0x85，84 字节胶囊）。
 *
 * PRXn_TYPE = 19
 * PRXn_PORT = 8089          Slamtec 出厂端口
 * PRXn_IP0..3               雷达地址，必须配置。默认 0.0.0.0 表示未设置，不会连接。
 *                           本机雷达 IP 尚未确认，固件不写死任何雷达地址。
 * 需要 AP_NETWORKING_ENABLED（带以太网的飞控，或 SITL）。不占用 NET_Pn / MAVLink UDP 端口。
 */
class AP_Proximity_RPLidarS3UDP : public AP_Proximity_RPLidarA2
{
public:
    AP_Proximity_RPLidarS3UDP(AP_Proximity &_frontend,
                              AP_Proximity::Proximity_State &prox_state,
                              AP_Proximity_Params &_params);

    ~AP_Proximity_RPLidarS3UDP() override;

    void update(void) override;

    static const struct AP_Param::GroupInfo var_info[];

protected:
    bool transport_ready() const override
    {
        return _connected && !_halted;
    }
    uint32_t transport_available() const override;
    uint32_t transport_read(uint8_t *buf, uint32_t maxlen) override;
    void transport_write(const uint8_t *buf, uint32_t len) override;
    void transport_discard_rx() override;
    void transport_halt() override
    {
        _halted = true;
    }
    bool prefer_s3_express() const override
    {
        return true;
    }
    bool slide_dense_on_checksum_fail() const override
    {
        return true;
    }
    bool count_valid_dense_capsule_as_activity() const override
    {
        return true;
    }
    bool database_push_every_dense_sample() const override
    {
        return false;
    }

private:
    void service_socket();
    void close_socket();

    AP_Int32 _port;
    // 0.0.0.0：未配置。连接前必须把 PRXn_IPn 设成雷达地址。
    AP_Networking_IPV4 _ip{"0.0.0.0"};

    SocketAPM *_sock {};
    bool _connected {};
    bool _halted {};
    uint32_t _connected_ip {};
    uint16_t _connected_port {};
    uint32_t _last_connect_attempt_ms {};
    uint32_t _last_config_msg_ms {};

    // ~70 KB/s 的 Dense 流在 200 Hz 的 proximity 更新下，8 KB 大约能扛 100 ms 的调度停顿。
    uint8_t _rx_storage[8192];
    ByteBuffer _rx;
    // 数据报暂存放在对象里，避免占用 ChibiOS 线程栈（栈上限约 1300 字节）。
    uint8_t _pkt[1500];
};

#endif // AP_PROXIMITY_RPLIDARS3UDP_ENABLED
