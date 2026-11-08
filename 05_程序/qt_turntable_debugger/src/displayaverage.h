#pragma once
#include <QVector>
#include <QtGlobal>
#include <cmath>
#include <limits>

namespace tt {
// Presentation only. Device time makes USB batching irrelevant to the window.
class DisplayAverage {
    struct Row {qint64 ms;double angle,speed;};
    QVector<Row> m_rows;
    double m_sumAngle=0,m_sumSpeed=0,m_lastAngle=0,m_unwrapped=0;
public:
    void clear(){*this=DisplayAverage{};}
    void append(qint64 ms,double angle,double speed){
        if(!std::isfinite(angle)||!std::isfinite(speed))return;
        if(!m_rows.isEmpty()&&ms<=m_rows.last().ms)return;
        if(!m_rows.isEmpty()&&ms-m_rows.last().ms>1000)clear();
        if(m_rows.isEmpty())m_unwrapped=angle;
        else{double d=std::fmod(angle-m_lastAngle+540.,360.)-180.;m_unwrapped+=d;}
        m_lastAngle=angle;m_sumAngle+=m_unwrapped;m_sumSpeed+=speed;
        m_rows.append({ms,m_unwrapped,speed});
        while(!m_rows.isEmpty()&&ms-m_rows.first().ms>=1000){
            m_sumAngle-=m_rows.first().angle;m_sumSpeed-=m_rows.first().speed;m_rows.remove(0);
        }
    }
    bool empty()const{return m_rows.isEmpty();}
    int count()const{return m_rows.size();}
    double position()const{
        if(empty())return std::numeric_limits<double>::quiet_NaN();
        double p=std::fmod(m_sumAngle/m_rows.size(),360.);return p<0?p+360.:p;
    }
    double velocity()const{return empty()?std::numeric_limits<double>::quiet_NaN():m_sumSpeed/m_rows.size();}
};

class DisplayClock {
    bool m_have=false;
    quint32 m_tick=0;
    qint64 m_ms=0;
public:
    bool reset=false;
    qint64 map(quint32 tick){
        reset=false;
        if(!m_have){m_have=true;m_tick=tick;return 0;}
        const qint32 delta=qint32(tick-m_tick);
        if(delta>1000||delta< -200){m_tick=tick;m_ms=0;reset=true;return 0;}
        if(delta>=0){m_ms+=delta;m_tick=tick;return m_ms;}
        return m_ms+delta; // A queued D7 frame may predate a later D0 frame.
    }
};
}
