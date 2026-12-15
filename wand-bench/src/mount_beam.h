#pragma once
#include <math.h>

struct WandMount {
    float bias[3], row0[3], row1[3], row2[3], forward[3], reference[2];
};

// All attitude calculations below use measured MPU axes. Only the result
// is rotated from magnetic NWU to reference-line / left / up.
inline bool mountBeam(const WandMount &fit, const float acc[3],
                      const float raw[3], float beam[3]) {
    float up[3], m[3];
    const float *rows[] = {fit.row0, fit.row1, fit.row2};
    float g = sqrtf(acc[0]*acc[0] + acc[1]*acc[1] + acc[2]*acc[2]);
    if (!(g > .90f && g < 1.10f)) return false;
    float vertical = 0, mag2 = 0, height = 0;
    for (int i=0; i<3; ++i) {
        up[i] = acc[i]/g;
        m[i] = 0;
        for (int j=0; j<3; ++j) m[i] += rows[i][j]*(raw[j]-fit.bias[j]);
        vertical += up[i]*m[i];
        mag2 += m[i]*m[i];
        height += up[i]*fit.forward[i];
    }
    float h = sqrtf(mag2-vertical*vertical);
    if (!(mag2 > 100 && mag2 < 10000 && h > 5)) return false;
    float n = 0, w = 0;
    for (int i=0; i<3; ++i) {
        int j=(i+1)%3, k=(i+2)%3;
        n += fit.forward[i]*(m[i]-vertical*up[i])/h;
        w += fit.forward[i]*(up[j]*m[k]-up[k]*m[j])/h;
    }
    beam[0] = fit.reference[0]*n - fit.reference[1]*w;
    beam[1] = fit.reference[1]*n + fit.reference[0]*w;
    beam[2] = height;
    return true;
}
