#include "../../esp32/balance_car/user_lib/hw/attitude_covariance.h"
#include <random>
#include <cmath>
#include <cstdio>
int main() {
 std::mt19937 random(400); std::uniform_real_distribution<float> dist(-.1f,.1f);float worst=0;
 for(int trial=0;trial<1000;++trial) {
  float p[6][6]={},copy[6][6],a[6][6],e[3][3],f[6][6]={},tmp[6][6]={},ref[6][6]={};
  for(auto &row:a)for(auto &v:row)v=dist(random);
  for(int i=0;i<6;++i)for(int j=0;j<6;++j){for(int k=0;k<6;++k)p[i][j]+=a[i][k]*a[j][k];if(i==j)p[i][j]+=.01f;copy[i][j]=p[i][j];}
  unsigned offset=trial%2?0:3;
  for(int i=0;i<6;++i)f[i][i]=1;
  for(int i=0;i<3;++i)for(int j=0;j<3;++j)f[i][j+offset]+=e[i][j]=dist(random);
  for(int i=0;i<6;++i)for(int j=0;j<6;++j)for(int k=0;k<6;++k)tmp[i][j]+=f[i][k]*p[k][j];
  for(int i=0;i<6;++i)for(int j=0;j<6;++j)for(int k=0;k<6;++k)ref[i][j]+=tmp[i][k]*f[j][k];
  attitude_covariance::transform(p,e,offset);
  for(int i=0;i<6;++i)for(int j=0;j<6;++j)worst=fmaxf(worst,fabsf(ref[i][j]-p[i][j]));
  float h[3][6]={},g[6][3],ph[6][3]={},s[3][3]={},joseph[6][6]={},ap[6][6]={};
  for(auto &row:h)for(auto &v:row)v=dist(random);
  for(auto &row:g)for(auto &v:row)v=dist(random); // Arbitrary gain, including projection and scaling.
  for(int i=0;i<6;++i)for(int j=0;j<3;++j)for(int k=0;k<6;++k)ph[i][j]+=p[i][k]*h[j][k];
  for(int i=0;i<3;++i)for(int j=0;j<3;++j){for(int k=0;k<6;++k)s[i][j]+=h[i][k]*ph[k][j];if(i==j)s[i][j]+=.0025f;}
  for(int i=0;i<6;++i)for(int j=0;j<6;++j){a[i][j]=i==j?1:0;for(int k=0;k<3;++k)a[i][j]-=g[i][k]*h[k][j];}
  for(int i=0;i<6;++i)for(int j=0;j<6;++j)for(int k=0;k<6;++k)ap[i][j]+=a[i][k]*p[k][j];
  for(int i=0;i<6;++i)for(int j=0;j<6;++j){for(int k=0;k<6;++k)joseph[i][j]+=ap[i][k]*a[j][k];for(int k=0;k<3;++k)joseph[i][j]+=.0025f*g[i][k]*g[j][k];}
  attitude_covariance::joseph(p,g,ph,s);
  for(int i=0;i<6;++i)for(int j=0;j<6;++j)worst=fmaxf(worst,fabsf(joseph[i][j]-p[i][j]));
 }
 printf("1000 SPD cases, max absolute error %.9g\n",worst);return worst>1.e-6f;
}
