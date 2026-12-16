#pragma once
#include <array>
#include <cmath>

namespace microtrack{
    template<int R, int C> struct Matrix{
        std::array<std::array<float, C>, R> data{};

        float& operator()(int r, int c) {
            return data[r][c];
        }

        float operator()(int r, int c) const{
            return data[r][c];
        }

        static Matrix<R, R> identity(){
            Matrix<R, R> I;
            for(int i=0; i<R; i++){
                I(i, i)=1.0f;
            }
            return I;
        }

        Matrix<R, C> operator+(const Matrix<R, C>& rhs) const{
            Matrix<R, C> res;
            for(int r=0; r<R; r++){
                for(int c=0; c<C; c++){
                    res(r, c)=(*this)(r, c)+rhs(r, c);
                }
            }
            return res;
        }

        Matrix<R, C> operator-(const Matrix<R, C>& rhs) const{
            Matrix<R, C> res;
            for(int r=0; r<R; r++){
                for(int c=0; c<C; c++){
                    res(r, c)=(*this)(r, c)-rhs(r, c);
                }
            }
            return res;
        }

        template<int K>
        Matrix<R, K> operator*(const Matrix<C, K>& rhs) const{
            Matrix<R, K> res;
            for(int r=0; r<R; r++){
                for(int k=0; k<K; k++){
                    for(int c=0; c<C; c++){
                        res(r, k)+=(*this)(r, c)*rhs(c, k);
                    }
                }
            }
            return res;
        }

        Matrix<C, R> transpose() const{
            Matrix<C, R> T;
            for(int r=0; r<R; r++){
                for(int c=0; c<C; c++){
                    T(c, r)=(*this)(r, c);
                }
            }
            return T;
        }
    };

    inline Matrix<2, 2> inverse_2x2(const Matrix<2, 2>& S){
        float a=S(0, 0);
        float b=S(0, 1);
        float c=S(1, 0);
        float d=S(1, 1);

        float det=a*d-b*c;
        if(std::abs(det)<1e-6f) return Matrix<2, 2>{};

        float inv_det=1.0f/det;
        Matrix<2, 2> Inv;
        Inv(0, 0)=d*inv_det;
        Inv(0, 1)=-b*inv_det;
        Inv(1, 0)=-c*inv_det;
        Inv(1, 1)=a*inv_det;

        return Inv;
    }
}