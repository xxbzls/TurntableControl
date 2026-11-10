#include "plotwidget.h"
#include <QApplication>
#include <QPainter>
#include <QPainterPath>
#include <QMouseEvent>
#include <QWheelEvent>
#include <cmath>
#include <limits>

PlotWidget::PlotWidget(Field f,QWidget *parent):QWidget(parent),m_field(f) {
    setMinimumHeight(145);setMinimumWidth(380);
    setToolTip(QStringLiteral("滚轮缩放时间范围；左键拖动查看历史；点击“跟随最新”恢复。绘图保留每像素内的最小/最大值。"));
}
const std::array<double,3> &PlotWidget::values(const PlotSample &s)const {
    switch(m_field){case Position:return s.position;case Velocity:return s.velocity;case Error:return s.error;default:return s.auxiliary;}
}
void PlotWidget::setPaused(bool p) {
    if(p && !m_paused && m_samples && !m_samples->isEmpty()) m_end=m_samples->last().time;
    m_paused=p;update();
}
void PlotWidget::paintEvent(QPaintEvent *) {
    QPainter p(this);p.fillRect(rect(),QColor("#101b2b"));
    const int heading=m_seriesNames.isEmpty()?29:46;
    const QRectF plot(112,heading,width()-133,height()-heading-26);
    const QStringList names={QStringLiteral("角度 / °"),QStringLiteral("反馈速度 / °/s"),
        QStringLiteral("目标位置残差 / °"),QStringLiteral("辅助输出 / 见协议说明")};
    p.setPen(QColor("#dce7f5"));p.drawText(12,19,m_title.isEmpty()?names[m_field]:m_title);
    const QColor colors[3]={QColor("#4cc9f0"),QColor("#ffbe66"),QColor("#83e5b4")};
    if(!m_seriesNames.isEmpty()){
        int x=112;
        for(int i=0;i<3&&i<m_seriesNames.size();++i)if(m_visible[i]&&!m_seriesNames[i].isEmpty()){
            p.setPen(QPen(colors[i],2));p.drawLine(x,33,x+14,33);p.drawText(x+20,37,m_seriesNames[i]);
            x+=p.fontMetrics().size(Qt::TextSingleLine,m_seriesNames[i]).width()+48;
        }
    }
    if(!m_samples || m_samples->isEmpty()) {p.drawText(plot,Qt::AlignCenter,QStringLiteral("等待有效反馈 · 未收到的数据不显示为0"));return;}
    const double oldest=m_samples->first().time, latest=m_samples->last().time;
    if(!m_paused){
        // A retained history view can expire as the buffer advances or the clock resets.
        if(m_end<oldest||m_end>latest)m_follow=true;
        if(m_follow)m_end=latest;
    }
    if(!m_follow||m_paused){
        p.setPen(QColor("#94a9c4"));
        p.drawText(QRectF(12,4,width()-24,20),Qt::AlignRight|Qt::AlignVCenter,
            m_paused?QStringLiteral("绘图已暂停 · 跟随最新可恢复"):QStringLiteral("历史视图 · 跟随最新可恢复"));
    }
    const double end=m_relativeTime?qMax(.1,m_end):m_end;
    const double span=m_relativeTime?qMin(m_window,end):m_window,begin=end-span;
    int first=0,last=m_samples->size();
    // 二分定位时间窗，1kHz长时间采集也不逐次扫描全部历史。
    int lo=0,hi=last;
    while(lo<hi){const int mid=(lo+hi)/2;if((*m_samples)[mid].time<begin)lo=mid+1;else hi=mid;}first=lo;
    lo=first;hi=last;
    while(lo<hi){const int mid=(lo+hi)/2;if((*m_samples)[mid].time<=end)lo=mid+1;else hi=mid;}last=lo;
    double ymin=std::numeric_limits<double>::infinity(),ymax=-ymin;
    for(int i=first;i<last;++i)for(int a=0;a<3;++a)if(m_visible[a]){
        const double y=values((*m_samples)[i])[a];if(std::isfinite(y)){ymin=qMin(ymin,y);ymax=qMax(ymax,y);}
    }
    if(!std::isfinite(ymin)){
        p.drawText(plot,Qt::AlignCenter,first==last?QStringLiteral("当前时间窗无数据，点击“跟随最新”恢复"):
            QStringLiteral("当前通道没有有效数据"));return;
    }
    const double margin=qMax((ymax-ymin)*.1,m_field==Error?.00001:.0001);
    ymin-=margin;ymax+=margin;
    const int precision=qBound(m_field==Error?6:4,int(std::ceil(-std::log10((ymax-ymin)/4)))+1,8);
    for(int i=0;i<=4;++i){
        const double y=plot.top()+plot.height()*i/4;
        p.setPen(QColor("#25354a"));p.drawLine(QPointF(plot.left(),y),QPointF(plot.right(),y));
        p.setPen(QColor("#94a9c4"));p.drawText(QRectF(1,y-9,105,18),Qt::AlignRight|Qt::AlignVCenter,
            QString::number(ymax-(ymax-ymin)*i/4,'f',precision));
        const double x=plot.left()+plot.width()*i/4;
        p.setPen(QColor("#25354a"));p.drawLine(QPointF(x,plot.top()),QPointF(x,plot.bottom()));
        p.setPen(QColor("#94a9c4"));p.drawText(QRectF(x-30,plot.bottom()+5,70,17),Qt::AlignCenter,QString::number(begin+span*i/4,'f',1));
    }
    p.setClipRect(plot.adjusted(-1,-1,1,1));
    auto yPixel=[&](double v){return plot.bottom()-(v-ymin)*plot.height()/(ymax-ymin);};
    for(int a=0;a<3;++a)if(m_visible[a]){
        p.setPen(QPen(colors[a],1.25));QPainterPath path;bool started=false;
        int bucket=-1;double minY=0,maxY=0,lastY=0;
        auto flush=[&](){if(bucket<0)return;const double x=plot.left()+bucket;
            p.drawLine(QPointF(x,yPixel(minY)),QPointF(x,yPixel(maxY)));
            if(!started){path.moveTo(x,yPixel(lastY));started=true;}else path.lineTo(x,yPixel(lastY));};
        for(int i=first;i<last;++i){const auto &s=(*m_samples)[i];const double v=values(s)[a];
            if(m_field==Position&&s.breakPositionBefore[a]){flush();bucket=-1;started=false;}
            if(!std::isfinite(v)){if(s.sparse)continue;flush();bucket=-1;started=false;continue;}
            const int b=int((s.time-begin)*plot.width()/span);
            if(b!=bucket){flush();bucket=b;minY=maxY=v;}else{minY=qMin(minY,v);maxY=qMax(maxY,v);}lastY=v;
        }
        flush();p.drawPath(path);
    }
}
void PlotWidget::wheelEvent(QWheelEvent *e){m_window=qBound(.1,m_window*(e->angleDelta().y()>0?.8:1.25),600.0);update();e->accept();}
void PlotWidget::mousePressEvent(QMouseEvent *e){
    if(e->button()==Qt::LeftButton){m_dragPosition=e->pos();m_dragging=false;}
}
void PlotWidget::mouseMoveEvent(QMouseEvent *e){
    if(!(e->buttons()&Qt::LeftButton)||!m_samples||m_samples->isEmpty())return;
    const int dx=e->pos().x()-m_dragPosition.x();
    if(!m_dragging&&std::abs(dx)<QApplication::startDragDistance())return;
    m_dragging=true;
    m_follow=false;
    const double latest=m_samples->last().time;
    const double earliestEnd=qMin(latest,m_samples->first().time+m_window);
    m_end=qBound(earliestEnd,m_end-dx*m_window/qMax(1,width()-133),latest);
    m_dragPosition=e->pos();
    update();
}
void PlotWidget::mouseReleaseEvent(QMouseEvent *){m_dragging=false;}
