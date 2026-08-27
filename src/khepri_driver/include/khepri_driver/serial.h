#pragma once

class Serial {
 public:
  Serial() { m_fd = -1; }
  ~Serial() {}

  bool Open(const char *device_name, int bau, bool debug = false);  // 引数は多分ストリームへのポインタ
  bool Receive(char *rec_buf, int len);
  int Receive(unsigned char *rec_buf, int len, bool debug = false);
  bool Send(const char *send_buf, int len);
  bool Send(unsigned char *send_buf, int len);
  bool Send(char *send_buf, int len);
  bool Send2(unsigned char *send_buf, int len, bool debug = false);
  bool Send2(char *send_buf, int len);
  bool Close(bool debug = false);
  bool IsOpen(bool debug = false);
  void BufClear();

 private:
  int m_fd;   // ファイルポインタ
  int m_bau;  // ボーレート
};