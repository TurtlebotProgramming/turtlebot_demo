#include <QApplication>
#include "client_ui/main_window.hpp"

int main(int argc, char *argv[])
{
  QApplication app(argc, argv);
  MainWindow w;
  w.show();
  return app.exec();
}
