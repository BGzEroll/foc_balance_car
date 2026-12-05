#pragma once

namespace attitude_covariance {
// F = I + E; only E[0:3, offset:offset+3] is nonzero.
inline void transform(float (&p)[6][6], const float (&e)[3][3], unsigned offset) {
    float temp[6][6], next[6][6];
    for(unsigned i=0;i<6;++i) for(unsigned j=0;j<6;++j) {
        temp[i][j]=p[i][j];
        if(i<3) for(unsigned k=0;k<3;++k) temp[i][j]+=e[i][k]*p[k+offset][j];
    }
    for(unsigned i=0;i<6;++i) for(unsigned j=0;j<6;++j) {
        next[i][j]=temp[i][j];
        if(j<3) for(unsigned k=0;k<3;++k) next[i][j]+=temp[i][k+offset]*e[j][k];
    }
    for(unsigned i=0;i<6;++i) for(unsigned j=0;j<6;++j) p[i][j]=next[i][j];
}
// Expanded Joseph update, valid for the projected/scaled (non-optimal) gain too.
// S = H P H' + R and PH = P H'. Never replace it with only (I-KH)P.
inline void joseph(float (&p)[6][6], const float (&gain)[6][3],
                   const float (&ph)[6][3], const float (&s)[3][3]) {
    float ks[6][3]={};
    for(unsigned i=0;i<6;++i) for(unsigned j=0;j<3;++j)
        for(unsigned k=0;k<3;++k) ks[i][j]+=gain[i][k]*s[k][j];
    for(unsigned i=0;i<6;++i) for(unsigned j=i;j<6;++j) {
        float value=.5f*(p[i][j]+p[j][i]);
        for(unsigned k=0;k<3;++k)
            value+=ks[i][k]*gain[j][k]-gain[i][k]*ph[j][k]-ph[i][k]*gain[j][k];
        p[i][j]=p[j][i]=value;
    }
}
}
