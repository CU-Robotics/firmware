#include <Arduino.h>
#include <QNEthernet.h>

#include "l3ptp.h"

const IPAddress adr{224, 0, 1, 129};
const IPAddress pAdr{224, 0, 0, 107};
const int eventPort = 319;
const int generalPort = 320;

// Packets each socket can hold between polls. QNEthernet's default is 1, so messages that arrive close together, like
// Announce and Follow_Up, would overwrite each other and the exchange would be lost.
const size_t receiveQueueSize = 4;

l3PTP::l3PTP(bool master_, bool slave_, bool p2p_) : PTPBase(master_, slave_, p2p_) {}

void l3PTP::initSockets() {
    eventSocket = new qindesign::network::EthernetUDP(receiveQueueSize);
    generalSocket = new qindesign::network::EthernetUDP(receiveQueueSize);

    const bool eventOk = eventSocket->beginMulticastWithReuse(adr, eventPort);
    const bool generalOk = generalSocket->beginMulticastWithReuse(adr, generalPort);

    if (!eventOk || !generalOk) {
        Serial.println("PTP: failed to initialize mutlicast sockets");
    }

    if (p2p) {
        pEventSocket = new qindesign::network::EthernetUDP(receiveQueueSize);
        pGeneralSocket = new qindesign::network::EthernetUDP(receiveQueueSize);

        const bool pEventOk = pEventSocket->beginMulticastWithReuse(pAdr, eventPort);
        const bool pGeneralOk = pGeneralSocket->beginMulticastWithReuse(pAdr, generalPort);

        if (!pEventOk || !pGeneralOk) {
            Serial.println("PTP: failed to initialize P2P multicast sockets");
        }
    }
}

void l3PTP::updateSockets() {
    const int esize = eventSocket->parsePacket();
    if (esize > 0) {
        timespec erecv_ts;
        eventSocket->timestamp(erecv_ts);
        uint8_t ebuf[esize];
        eventSocket->read(ebuf, esize);
        parsePTPMessage(ebuf, esize, erecv_ts);
    }

    const int gsize = generalSocket->parsePacket();
    if (gsize > 0) {
        timespec grecv_ts;
        generalSocket->timestamp(grecv_ts);
        uint8_t gbuf[gsize];
        generalSocket->read(gbuf, gsize);
        parsePTPMessage(gbuf, gsize, grecv_ts);
    }
    if (p2p) {
        const int esize = pEventSocket->parsePacket();
        if (esize > 0) {
            timespec erecv_ts;
            pEventSocket->timestamp(erecv_ts);
            uint8_t ebuf[esize];
            pEventSocket->read(ebuf, esize);
            parsePTPMessage(ebuf, esize, erecv_ts);
        }

        const int gsize = pGeneralSocket->parsePacket();
        if (gsize > 0) {
            timespec grecv_ts;
            pGeneralSocket->timestamp(grecv_ts);
            uint8_t gbuf[gsize];
            pGeneralSocket->read(gbuf, gsize);
            parsePTPMessage(gbuf, gsize, grecv_ts);
        }
    }
}

bool l3PTP::sendPTPMessage(const uint8_t *buf, int size, bool generalMessage) {
    if (generalMessage) {
        return generalSocket->send(adr, generalPort, buf, size);
    }
    return eventSocket->send(adr, eventPort, buf, size);
}
