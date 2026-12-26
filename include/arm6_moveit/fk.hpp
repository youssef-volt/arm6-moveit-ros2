// Forward kinematics for the six-axis arm in urdf/arm6.urdf.xacro, with no ROS in it.
//
// The chain is the same one the URDF describes, written out here so a test can check the numbers a
// planner produces against a model that does not depend on the planner agreeing with itself. The
// geometry constants are the ones in the URDF; a test holds two poses to closed-form expectations and
// the README says that is what is checked and what is not.
#ifndef ARM6_MOVEIT__FK_HPP_
#define ARM6_MOVEIT__FK_HPP_

#include <array>
#include <cmath>

namespace arm6_moveit
{

// The geometry, in metres. Every one of these appears in the URDF as a joint origin or a link length.
struct Geometry
{
  double base_height = 0.10;      // base_link to joint1
  double shoulder_offset = 0.05;  // joint1 to joint2, along +x
  double shoulder_height = 0.15;  // joint2 height above joint1, along +z
  double upper_arm = 0.30;        // joint2 to joint3
  double forearm = 0.25;          // joint3 to joint4
  double wrist_1 = 0.06;          // joint4 to joint5
  double wrist_2 = 0.06;          // joint5 to joint6
  double tool = 0.04;             // joint6 to tool0
};

struct Mat4
{
  std::array<std::array<double, 4>, 4> m{};

  static Mat4 identity()
  {
    Mat4 out;
    for (int i = 0; i < 4; ++i) {
      out.m[i][i] = 1.0;
    }
    return out;
  }

  Mat4 operator*(const Mat4 & other) const
  {
    Mat4 out;
    for (int i = 0; i < 4; ++i) {
      for (int j = 0; j < 4; ++j) {
        double sum = 0.0;
        for (int k = 0; k < 4; ++k) {
          sum += m[i][k] * other.m[k][j];
        }
        out.m[i][j] = sum;
      }
    }
    return out;
  }

  std::array<double, 3> translation() const {return {m[0][3], m[1][3], m[2][3]};}
};

inline Mat4 translate(double x, double y, double z)
{
  Mat4 out = Mat4::identity();
  out.m[0][3] = x;
  out.m[1][3] = y;
  out.m[2][3] = z;
  return out;
}

inline Mat4 rotate_z(double q)
{
  Mat4 out = Mat4::identity();
  const double c = std::cos(q), s = std::sin(q);
  out.m[0][0] = c; out.m[0][1] = -s;
  out.m[1][0] = s; out.m[1][1] = c;
  return out;
}

inline Mat4 rotate_y(double q)
{
  Mat4 out = Mat4::identity();
  const double c = std::cos(q), s = std::sin(q);
  out.m[0][0] = c; out.m[0][2] = s;
  out.m[2][0] = -s; out.m[2][2] = c;
  return out;
}

inline Mat4 rotate_x(double q)
{
  Mat4 out = Mat4::identity();
  const double c = std::cos(q), s = std::sin(q);
  out.m[1][1] = c; out.m[1][2] = -s;
  out.m[2][1] = s; out.m[2][2] = c;
  return out;
}

// base_link -> tool0, joint by joint. The joint order and axes match the URDF:
//   q1 yaw about z, q2 pitch about y, q3 pitch about y, q4 roll about x, q5 pitch about y, q6 roll about x
inline Mat4 forward(const std::array<double, 6> & q, const Geometry & g = Geometry{})
{
  Mat4 t = Mat4::identity();
  t = t * translate(0.0, 0.0, g.base_height) * rotate_z(q[0]);
  t = t * translate(g.shoulder_offset, 0.0, g.shoulder_height) * rotate_y(q[1]);
  t = t * translate(0.0, 0.0, g.upper_arm) * rotate_y(q[2]);
  t = t * translate(0.0, 0.0, g.forearm) * rotate_x(q[3]);
  t = t * translate(0.0, 0.0, g.wrist_1) * rotate_y(q[4]);
  t = t * translate(0.0, 0.0, g.wrist_2) * rotate_x(q[5]);
  t = t * translate(0.0, 0.0, g.tool);
  return t;
}

// The rotation angle between two orientations, which is the number the demo prints as its error.
inline double orientation_error(const Mat4 & a, const Mat4 & b)
{
  double trace = 0.0;
  for (int i = 0; i < 3; ++i) {
    for (int k = 0; k < 3; ++k) {
      trace += a.m[k][i] * b.m[k][i];
    }
  }
  // trace is the Frobenius inner product of the two rotation blocks: 3 at identity, -1 at a half turn
  const double c = (trace - 1.0) / 2.0;
  const double clamped = c > 1.0 ? 1.0 : (c < -1.0 ? -1.0 : c);
  return std::acos(clamped);
}

}  // namespace arm6_moveit

#endif  // ARM6_MOVEIT__FK_HPP_
