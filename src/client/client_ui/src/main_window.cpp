#include "client_ui/main_window.hpp"

MainWindow::MainWindow(QWidget *parent)
: QDialog(parent), ui_(new Ui::Dialog)
{
  ui_->setupUi(this);
  qnode_ = new QNode();
  QObject::connect(qnode_, SIGNAL(rosShutDown()), this, SLOT(close()));
}

MainWindow::~MainWindow()
{
  delete ui_;
}

void MainWindow::on_deliver_button_clicked()
{
  qnode_->publish_deliver(0);
}

void MainWindow::on_putback_button_clicked()
{
  qnode_->publish_putback(0);
}
