#pragma once
#include <QWidget>
#include <QVector>
#include <QStringList>
#include <array>

struct PlotSample {
    double time=0;
    bool sparse=false; // Absent fields in mixed-rate rows are not data gaps.
    // A single-turn angle wraps at 0/360; do not connect across that boundary.
    std::array<bool,3> breakPositionBefore{{false,false,false}};
    std::array<double,3> position{{0,0,0}}, velocity{{0,0,0}}, error{{0,0,0}}, auxiliary{{0,0,0}};
};
class PlotWidget : public QWidget {
    Q_OBJECT
public:
    enum Field { Position, Velocity, Error, Auxiliary };
    explicit PlotWidget(Field field, QWidget *parent=nullptr);
    void setSamples(const QVector<PlotSample> *samples) { m_samples=samples; }
    void setWindow(double seconds) { m_window=seconds; update(); }
    void setAxisVisible(int axis,bool visible) { m_visible[axis]=visible;update(); }
    void setPaused(bool paused);
    void setFollow(bool follow) { m_follow=follow;update(); }
    void setTitle(const QString &title) { m_title=title;update(); }
    void setField(Field field) { m_field=field;update(); }
    void setSeriesNames(const QStringList &names) { m_seriesNames=names;update(); }
    void setRelativeTime(bool enabled) { m_relativeTime=enabled;update(); }
protected:
    void paintEvent(QPaintEvent *) override;
    void wheelEvent(QWheelEvent *) override;
    void mousePressEvent(QMouseEvent *) override;
    void mouseMoveEvent(QMouseEvent *) override;
    void mouseReleaseEvent(QMouseEvent *) override;
private:
    const std::array<double,3> &values(const PlotSample &) const;
    Field m_field;
    const QVector<PlotSample> *m_samples=nullptr;
    std::array<bool,3> m_visible{{true,true,true}};
    double m_window=10, m_end=0;
    bool m_paused=false, m_follow=true, m_dragging=false;
    bool m_relativeTime=false;
    QPoint m_dragPosition;
    QString m_title;
    QStringList m_seriesNames;
};
