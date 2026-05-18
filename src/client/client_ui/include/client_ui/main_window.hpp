#ifndef CLIENT_UI_MAIN_WINDOW_HPP
#define CLIENT_UI_MAIN_WINDOW_HPP

#include <QDialog>
#include "qnode.hpp"
#include "ui_mainwindow.h"

class MainWindow : public QDialog
{
  Q_OBJECT
public:
  explicit MainWindow(QWidget *parent = nullptr);
  ~MainWindow();

private slots:
  void on_deliver_button_clicked();
  void on_putback_button_clicked();

private:
  Ui::Dialog *ui_;
  QNode *qnode_;
};

#endif
