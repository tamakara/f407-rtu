#ifndef MQTT_BRIDGE_H
#define MQTT_BRIDGE_H

#include <stdbool.h>
#include <stddef.h>

#define MQTT_TOPIC_TELEMETRY "rtu/f407/telemetry"
#define MQTT_TOPIC_STATUS    "rtu/f407/status"
#define MQTT_TOPIC_CMD       "rtu/f407/cmd"
#define MQTT_TOPIC_CMD_ACK   "rtu/f407/cmd_ack"

typedef void (*mqtt_cmd_cb_t)(const char *payload, void *user_ctx);

typedef struct mqtt_bridge mqtt_bridge_t;

mqtt_bridge_t *mqtt_bridge_create(const char *broker_uri, const char *client_id,
                                  mqtt_cmd_cb_t cmd_cb, void *user_ctx);
void mqtt_bridge_destroy(mqtt_bridge_t *mb);

bool mqtt_bridge_connect(mqtt_bridge_t *mb);
bool mqtt_bridge_is_connected(mqtt_bridge_t *mb);

/* QoS 1 发布并阻塞等待 Broker 返回 PUBACK (确保送达才返回 true) */
bool mqtt_bridge_publish_qos1(mqtt_bridge_t *mb, const char *topic,
                              const char *payload, bool retained);

#endif /* MQTT_BRIDGE_H */
