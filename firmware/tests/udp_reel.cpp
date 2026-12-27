// Prise UDP du simulateur, limitee a ce PC (127.0.0.1).
#include <cstdint>
#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
typedef int socklen_t_;
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/socket.h>
typedef socklen_t socklen_t_;
#endif
static long long prise = -1;

bool udpOuvrir(uint16_t port) {
#ifdef _WIN32
  WSADATA d;
  WSAStartup(MAKEWORD(2, 2), &d);
#endif
  prise = (long long)socket(AF_INET, SOCK_DGRAM, 0);
#ifdef _WIN32
  u_long nb = 1;
  ioctlsocket((SOCKET)prise, FIONBIO, &nb);
#else
  fcntl((int)prise, F_SETFL, O_NONBLOCK);
#endif
  sockaddr_in a = {};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  return bind(prise, (sockaddr*)&a, sizeof(a)) == 0;
}

int udpRecevoir(char* buf, int max, uint32_t* ip, uint16_t* port) {
  sockaddr_in a = {};
  socklen_t_ n = sizeof(a);
  int r = (int)recvfrom(prise, buf, max, 0, (sockaddr*)&a, &n);
  if (r > 0) { *ip = a.sin_addr.s_addr; *port = ntohs(a.sin_port); }
  return r;
}

void udpEnvoyer(const char* buf, int n, uint32_t ip, uint16_t port) {
  sockaddr_in a = {};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  a.sin_addr.s_addr = ip;
  sendto(prise, buf, n, 0, (sockaddr*)&a, sizeof(a));
}
