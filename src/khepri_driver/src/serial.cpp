#include <errno.h>
#include <fcntl.h>
#include <khepri_driver/serial.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

// #define CN_PYXIS

// シリアルポートが開いているか判定
bool Serial::IsOpen(bool debug) {
  if (m_fd < 0) return false;
  int status;
  if (ioctl(m_fd, TIOCMGET, &status) == -1) {
    if (errno == ENODEV) {
      if (debug) fprintf(stdout, "Device disconnected (ENODEV)\n");
      return false;
    } else {
      if (debug) fprintf(stdout, "ioctl error: %s", strerror(errno));
      return false;
    }
  }
  return true;
}

// シリアルポートの初期化
bool Serial::Open(const char *device_name, int bau, bool debug) {
  struct termios termCfg;
  int retVal;

  //  m_fd = open(device_name, O_RDWR | O_NOCTTY| O_NONBLOCK);
  m_fd = open(device_name, O_RDWR | O_NONBLOCK);
  //  m_fd = open(device_name, O_RDWR | O_NOCTTY);
  // m_portFd = open(port, O_RDWR | O_NOCTTY);
  if (m_fd < 0) {
    if (debug) printf("%s not open\n", device_name);
    return false;
  }

  memset(&termCfg, 0, sizeof(termCfg));

  cfmakeraw(&termCfg);

  termCfg.c_iflag |= IGNPAR;                   // パリティエラーを無視
  termCfg.c_iflag &= ~(IXON | IXOFF | INPCK);  // フロー制御なし，パリティチェックなし
                                               //  // 受信有効, データビット数 8bit ,モデム制御なし
  termCfg.c_cflag |= (CREAD | CS8 | CLOCAL);
  //  // ストップビット 1 bit, CTS/RTS(ハードウェア)フロー制御無効
  termCfg.c_cflag &= ~(CSTOPB | CRTSCTS);
  termCfg.c_lflag &= ~(PARENB);         // パリティチェックなし
  termCfg.c_lflag &= ~(ECHO | ICANON);  // エコー，行編集を無効化

#if defined(CN_PYXIS)
  termCfg.c_cc[VMIN] = 0;  // non-blocking
  termCfg.c_cc[VTIME] = 0;
#endif

  if (bau == 115200) {
    cfsetispeed(&termCfg, B115200);
    cfsetospeed(&termCfg, B115200);
  } else if (bau == 38400) {
    cfsetispeed(&termCfg, B38400);
    cfsetospeed(&termCfg, B38400);
  }
  retVal = tcsetattr(m_fd, TCSANOW, &termCfg);
  if (retVal == -1) {
    perror("tcsetattr():");
  }
  retVal = tcflush(m_fd, TCIOFLUSH);
  if (retVal == -1) {
    perror("tcflush():");
  }
  return true;
}

bool Serial::Receive(char *rec_buf, int len) {
  int rcv_cnt = -1;
  rcv_cnt = read(m_fd, rec_buf, len);

  if (rcv_cnt < 0) {
    fprintf(stdout, "CHILD:Could not read from serial port\n");
    return false;
  }
  return true;
}

int Serial::Receive(unsigned char *rec_buf, int len, bool debug) {
  int rcv_cnt = -1;
  rcv_cnt = read(m_fd, rec_buf, len);

  if (rcv_cnt < 0) {
    int err_num = errno;
    if (debug) fprintf(stdout, "CHILD:Could not read from serial port\n");
    if (debug) fprintf(stdout, "Error msg : %s\n", strerror(err_num));
  }
  return rcv_cnt;
}

void Serial::BufClear() {
  tcflush(m_fd, TCIFLUSH);
  tcflush(m_fd, TCOFLUSH);
}

bool Serial::Send(const char *send_buf, int len) {
  int write_cnt = -1;
  write_cnt = write(m_fd, send_buf, len);

  if (write_cnt < 0) {
    int err_num = errno;
    fprintf(stdout, "Could not write to serial port %d\n", write_cnt);
    fprintf(stdout, "Error msg : %s", strerror(err_num));
    return false;
  }
  return true;
}

bool Serial::Send(unsigned char *send_buf, int len) {
  int write_cnt = -1;
  write_cnt = write(m_fd, send_buf, len);

  if (write_cnt < 0) {
    int err_num = errno;
    fprintf(stdout, "Could not write to serial port %d\n", write_cnt);
    fprintf(stdout, "Error msg : %s", strerror(err_num));
    return false;
  }
  return true;
}

bool Serial::Send2(char *send_buf, int len) {
  int write_cnt = -1;
  for (int i = 0; i < len; i++) write_cnt = write(m_fd, &send_buf[i], 1);

  if (write_cnt < 0) {
    int err_num = errno;
    fprintf(stdout, "Could not write to serial port %d\n", write_cnt);
    fprintf(stdout, "Error msg : %s\n", strerror(err_num));
    return false;
  }
  return true;
}

bool Serial::Send2(unsigned char *send_buf, int len, bool debug) {
  int write_cnt = -1;
  for (int i = 0; i < len; i++) write_cnt = write(m_fd, &send_buf[i], 1);

  if (write_cnt < 0) {
    int err_num = errno;
    if (debug) fprintf(stdout, "Could not write to serial port %d\n", write_cnt);
    if (debug) fprintf(stdout, "Error msg : %s\n", strerror(err_num));
    return false;
  }

  return true;
}

bool Serial::Close(bool debug) {
  if (debug) fprintf(stdout, "Close port \n");
  close(m_fd);
  return true;
}