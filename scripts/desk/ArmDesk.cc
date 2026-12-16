#include <ignition/gui/Plugin.hh>
#include <ignition/plugin/Register.hh>
#include <QCoreApplication>
#include <QGuiApplication>
#include <QJsonDocument>
#include <QJsonObject>
#include <QKeyEvent>
#include <QProcess>
#include <QQuickItem>
#include <QQuickWindow>
#include <QSet>
#include <QTimer>
#include <QElapsedTimer>
#include <chrono>

class ArmDesk : public ignition::gui::Plugin {
  Q_OBJECT
  Q_PROPERTY(QVariantMap data READ data NOTIFY changed)
 public:
  QVariantMap data() const {return state;}
  ~ArmDesk() override {
    pulse.stop();
    if (qApp) qApp->removeEventFilter(this);
    if (driver.state() != QProcess::NotRunning) {
      send("stop"); driver.closeWriteChannel();
      if (!driver.waitForFinished(3500)) {
        driver.terminate();
        if (!driver.waitForFinished(2500)) {driver.kill();driver.waitForFinished(500);}
      }
    }
  }
  void LoadConfig(const tinyxml2::XMLElement *) override {
    title="Arm control";
    qApp->installEventFilter(this);
    connect(&driver, &QProcess::readyReadStandardOutput, this, [this](){
      while (driver.canReadLine()) {
        const auto doc=QJsonDocument::fromJson(driver.readLine());
        if (!doc.isObject()) continue;
        state=doc.object().toVariantMap();
        received.restart(); emit changed();
      }
    });
    connect(&driver,&QProcess::readyReadStandardError,this,[this](){
      auto err=driver.readAllStandardError();
      fprintf(stderr,"%s",err.constData()); fflush(stderr);
    });
    connect(&driver, qOverload<int,QProcess::ExitStatus>(&QProcess::finished),this,[this](){
      state={{"note","Controller stopped. Reopen Gazebo."}}; emit changed();
    });
    const QString base=qEnvironmentVariable("ARM_DESK_DIR");
    if (base.isEmpty()) return;
    driver.setWorkingDirectory(base);
    driver.start("/usr/bin/python3", {"-u", base+"/control.py"});
    connect(&pulse,&QTimer::timeout,this,[this](){
      if (received.isValid() && received.elapsed()>1200 && !state.isEmpty()) {
        held.clear(); state.clear(); emit changed();
      }
      if (!active()) held.clear();
      send("beat");
    });
    pulse.start(40);
  }
  Q_INVOKABLE void selectMode(int n) {held.clear();send("mode",n);}
  Q_INVOKABLE void stopAll() {held.clear(); send("stop");}
  Q_INVOKABLE void button(int key, bool down) {
    if (!down) {held.remove(key);send("up",key);}
    else if (active() && key!=0 && std::abs(key)<=6 && !held.contains(key)) {
      held.insert(key);send("down",key);
    }
  }
 signals:
  void changed();
 private:
  bool active() const {
    auto item=PluginItem();
    auto window=item ? item->window() : nullptr;
    return window && item->isVisible() && window->isActive() &&
      window->visibility()!=QWindow::Minimized && QGuiApplication::focusWindow()==window;
  }
  void send(const QString &op, int arg=0) {
    if (driver.state()!=QProcess::Running || driver.bytesToWrite()>2048) return;
    int mask=0;
    for (auto key:held) mask |= (1 << (key>0 ? key-1 : 5-key));
    const auto stamp=std::chrono::steady_clock::now().time_since_epoch();
    const double seconds=std::chrono::duration<double>(stamp).count();
    QJsonObject msg{{"op",op},{"arg",arg},{"mask",mask},{"focus",active()},{"t",seconds}};
    driver.write(QJsonDocument(msg).toJson(QJsonDocument::Compact)+"\n");
  }
  bool eventFilter(QObject *obj, QEvent *event) override {
    const auto kind=event->type();
    if (kind==QEvent::ApplicationDeactivate || kind==QEvent::WindowDeactivate) {
      if (kind==QEvent::ApplicationDeactivate || (PluginItem() && obj==PluginItem()->window())) {
        held.clear();send("blur");
      }
    }
    if (kind!=QEvent::KeyPress && kind!=QEvent::KeyRelease && kind!=QEvent::ShortcutOverride)
      return false;
    if (!active() || obj!=PluginItem()->window()) return false;
    auto k=static_cast<QKeyEvent*>(event);
    const int code=k->key();
    const int index=QString("QWERTYASDFGH").indexOf(QChar(code & 0xffff));
    const int direction=(index<0 || code>127) ? 0 : (index<6?index+1:5-index);
    const bool mode=code>=Qt::Key_F5 && code<=Qt::Key_F8;
    if (!direction && !mode && code!=Qt::Key_Space) return false;
    if ((k->modifiers() & (Qt::AltModifier|Qt::ControlModifier|Qt::MetaModifier))
        && kind!=QEvent::KeyRelease) return false;
    event->accept();
    if (kind==QEvent::ShortcutOverride || k->isAutoRepeat()) return true;
    const bool down=kind==QEvent::KeyPress;
    if (direction) button(direction,down);
    else if (down && mode) selectMode(code-Qt::Key_F5);
    else if (down) stopAll();
    return true;
  }
  QProcess driver;
  QTimer pulse;
  QElapsedTimer received;
  QSet<int> held;
  QVariantMap state;
};
IGNITION_ADD_PLUGIN(ArmDesk, ignition::gui::Plugin)
#include "ArmDesk.moc"
