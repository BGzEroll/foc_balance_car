#define main validation_main
#include "check_lqi.cpp"
#undef main
int main() {
 for(float tau:{.075f,.1f,.125f,.15f})for(float cap:{.2f,.3f,.4f}) {
  const auto p=pulse(tau,.2f,cap);
  printf("tau=%.3f cap=%.2f peak=%.5f current=%.5f t50=%.3f\n",tau,cap,p.peak,p.current,p.response50);
 }
}
