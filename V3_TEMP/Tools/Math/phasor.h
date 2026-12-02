#ifndef MATH_PHASOR_H
#define MATH_PHASOR_H
typedef struct { float real,imag; } Phasor;
/* Synchronous projection onto sine and cosine references (caller supplies the window). */
void Phasor_Accumulate(Phasor *sum,float sample,float sine,float cosine);
/* Twelve equally spaced signed responses; output is a half-turn axis, in electrical radians. */
int Phasor_SecondHarmonicAxis12(const float response[12],float minimum_squared,float *axis_rad);
Phasor Phasor_Multiply(Phasor a,Phasor b);
Phasor Phasor_Subtract(Phasor a,Phasor b);
float Phasor_Energy(Phasor a);
/* Real part of a/b. b2 is the validated squared magnitude of b. */
float Phasor_RealRatio(Phasor a,Phasor b,float b2);
Phasor Phasor_Fundamental8(const float bins[8],float scale);
float Math_MedianInPlace(float *values,unsigned count);
#endif
