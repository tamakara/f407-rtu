#include "mqtt_bridge.h"

#include <MQTTClient.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

struct mqtt_bridge
{
    MQTTClient client;
    char broker_uri[128];
    char client_id[64];
    mqtt_cmd_cb_t cmd_cb;
    void *user_ctx;
    pthread_mutex_t mu;
    bool connected;
};

static void on_conn_lost(void *context, char *cause)
{
    mqtt_bridge_t *mb = (mqtt_bridge_t *)context;
    pthread_mutex_lock(&mb->mu);
    mb->connected = false;
    pthread_mutex_unlock(&mb->mu);
    printf("[MQTT] Connection lost (cause=%s)\n", cause ? cause : "unknown");
}

static int on_msg_arrived(void *context, char *topicName, int topicLen, MQTTClient_message *message)
{
    mqtt_bridge_t *mb = (mqtt_bridge_t *)context;
    (void)topicLen;

    if ((message != NULL) && (message->payload != NULL) && (message->payloadlen > 0))
    {
        char buf[256];
        size_t copy_len = (size_t)message->payloadlen;
        if (copy_len >= sizeof(buf))
        {
            copy_len = sizeof(buf) - 1U;
        }
        memcpy(buf, message->payload, copy_len);
        buf[copy_len] = '\0';

        printf("[MQTT] Downlink on '%s': %s\n", topicName ? topicName : "", buf);
        if (mb->cmd_cb != NULL)
        {
            mb->cmd_cb(buf, mb->user_ctx);
        }
    }

    MQTTClient_freeMessage(&message);
    MQTTClient_free(topicName);
    return 1; /* 返回 1 表示已成功消费消息 */
}

mqtt_bridge_t *mqtt_bridge_create(const char *broker_uri, const char *client_id,
                                  mqtt_cmd_cb_t cmd_cb, void *user_ctx)
{
    mqtt_bridge_t *mb = calloc(1U, sizeof(*mb));
    if (mb == NULL)
    {
        return NULL;
    }

    snprintf(mb->broker_uri, sizeof(mb->broker_uri), "%s",
             (broker_uri != NULL) ? broker_uri : "tcp://127.0.0.1:1883");
    snprintf(mb->client_id, sizeof(mb->client_id), "%s",
             (client_id != NULL) ? client_id : "f407-rtu-gateway");
    mb->cmd_cb = cmd_cb;
    mb->user_ctx = user_ctx;
    pthread_mutex_init(&mb->mu, NULL);

    int rc = MQTTClient_create(&mb->client, mb->broker_uri, mb->client_id,
                               MQTTCLIENT_PERSISTENCE_NONE, NULL);
    if (rc != MQTTCLIENT_SUCCESS)
    {
        fprintf(stderr, "[MQTT] MQTTClient_create failed (rc=%d)\n", rc);
        pthread_mutex_destroy(&mb->mu);
        free(mb);
        return NULL;
    }

    (void)MQTTClient_setCallbacks(mb->client, mb, on_conn_lost, on_msg_arrived, NULL);
    return mb;
}

void mqtt_bridge_destroy(mqtt_bridge_t *mb)
{
    if (mb == NULL)
    {
        return;
    }

    if (mqtt_bridge_is_connected(mb))
    {
        (void)mqtt_bridge_publish_qos1(mb, MQTT_TOPIC_STATUS,
                                       "{\"status\":\"offline\",\"reason\":\"graceful_stop\"}", true);
        (void)MQTTClient_disconnect(mb->client, 1000);
    }

    MQTTClient_destroy(&mb->client);
    pthread_mutex_destroy(&mb->mu);
    free(mb);
}

bool mqtt_bridge_is_connected(mqtt_bridge_t *mb)
{
    bool state;
    if (mb == NULL)
    {
        return false;
    }
    pthread_mutex_lock(&mb->mu);
    state = mb->connected && (MQTTClient_isConnected(mb->client) != 0);
    mb->connected = state;
    pthread_mutex_unlock(&mb->mu);
    return state;
}

bool mqtt_bridge_connect(mqtt_bridge_t *mb)
{
    if (mb == NULL)
    {
        return false;
    }

    if (mqtt_bridge_is_connected(mb))
    {
        return true;
    }

    MQTTClient_connectOptions conn_opts = MQTTClient_connectOptions_initializer;
    MQTTClient_willOptions will_opts = MQTTClient_willOptions_initializer;

    /* 遗嘱消息 (LWT): 当网关被 kill -9 强杀或断电时, Broker 自动广播 offline */
    will_opts.topicName = MQTT_TOPIC_STATUS;
    will_opts.message   = "{\"status\":\"offline\",\"reason\":\"lwt\"}";
    will_opts.qos       = 1;
    will_opts.retained  = 1;

    conn_opts.keepAliveInterval = 5;
    conn_opts.cleansession      = 1;
    conn_opts.connectTimeout    = 3;
    conn_opts.will              = &will_opts;

    pthread_mutex_lock(&mb->mu);
    int rc = MQTTClient_connect(mb->client, &conn_opts);
    if (rc != MQTTCLIENT_SUCCESS)
    {
        mb->connected = false;
        pthread_mutex_unlock(&mb->mu);
        return false;
    }

    (void)MQTTClient_subscribe(mb->client, MQTT_TOPIC_CMD, 1);
    mb->connected = true;
    pthread_mutex_unlock(&mb->mu);

    (void)mqtt_bridge_publish_qos1(mb, MQTT_TOPIC_STATUS,
                                   "{\"status\":\"online\"}", true);
    printf("[MQTT] Connected to %s (LWT armed, subscribed '%s')\n",
           mb->broker_uri, MQTT_TOPIC_CMD);
    return true;
}

bool mqtt_bridge_publish_qos1(mqtt_bridge_t *mb, const char *topic,
                              const char *payload, bool retained)
{
    if ((mb == NULL) || (topic == NULL) || (payload == NULL))
    {
        return false;
    }

    MQTTClient_message msg = MQTTClient_message_initializer;
    MQTTClient_deliveryToken token = 0;

    msg.payload    = (void *)payload;
    msg.payloadlen = (int)strlen(payload);
    msg.qos        = 1;
    msg.retained   = retained ? 1 : 0;

    pthread_mutex_lock(&mb->mu);
    if (!mb->connected)
    {
        pthread_mutex_unlock(&mb->mu);
        return false;
    }

    int rc = MQTTClient_publishMessage(mb->client, topic, &msg, &token);
    if (rc == MQTTCLIENT_SUCCESS)
    {
        /* 严格等待 Broker 返回 QoS1 PUBACK 确认才算成功 */
        rc = MQTTClient_waitForCompletion(mb->client, token, 3000UL);
    }

    if (rc != MQTTCLIENT_SUCCESS)
    {
        mb->connected = false;
        pthread_mutex_unlock(&mb->mu);
        return false;
    }

    pthread_mutex_unlock(&mb->mu);
    return true;
}
