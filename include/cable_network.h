#ifndef CABLE_NETWORK_H
#define CABLE_NETWORK_H

#pragma once
#include "UI.h"
#include "vec2.h"
#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

struct Particle {
  Vec2 pos;
  Vec2 prev;        // position before the current substep
  Vec2 vel;
  Vec2 force;       // external force (hooks) for the current substep
  double invMass;   // 0 -> fixed anchor
};

// distance constraint between two particles
struct Link {
  int a;
  int b;
  double rest;
};

enum class CableType {
  HANGING, // one end on the canopy, one end free
  DRAPED,  // both ends on the canopy
  TANGLED, // one end on the canopy, one end knotted into another cable
  SUPPORT, // one end on the canopy, one end on the corner of a billboard
  EDGE     // edge of a billboard, rigid, only there to hold on to
};

struct Cable {
  std::vector<int> ids; // particle indices from the first to the last end
  CableType type;
  double segment; // rest length between particles
  double shade;   // [0, 1] for drawing variation
  int firstLink;  // its links and bends are stored consecutively
  int firstBend;
  double bendOff = 0; // s without bending (lets a loop collapse)

  // step of u of about half a meter (segments of the vines: 1, the edges of
  // the billboards are a single long one)
  double gripStep() const {
    return 1.0 / std::max(1.0, std::round(segment / 0.5));
  }
};

// rigid rectangle hanging from two cables at its top corners
struct Board {
  int corners[4]; // particles: top left, top right, bottom right, bottom left
  Vec2 size;
};

struct BoardPose {
  Vec2 pos; // center
  double theta;
};

// point along a cable: u = segment index + fraction inside the segment
struct CablePoint {
  int cable = -1;
  double u = 0;
  bool valid() const { return cable >= 0; }
};

// how the cables are drawn (the city decides, they belong to its layer)
struct CableStyle {
  double alpha = 180;      // alpha of the faintest cable
  double alphaSpread = 0;  // added depending on the cable's shade
  bool mounts = true;      // circles where the cables hang from the city
};

// vines hanging from the buildings, simulated with position based dynamics
// the anchors are kinematic and follow the growing city
class CableNetwork {
public:
  CableNetwork();
  ~CableNetwork();

  // anchors, sizes of the billboards
  void generate(unsigned, double, double, const std::vector<Vec2> &,
                const std::vector<Vec2> & = {});
  void clearForces();
  void substep(double);

  // anchors move from their current to new positions over the substeps
  void setAnchorTargets(const std::vector<Vec2> &);
  void moveAnchors(double); // 0 ... 1 of the way
  void payOut();            // lengthen cables pulled taut by their anchors
  void unloop(double);      // find cables crossing themselves, relax them

  Vec2 getPoint(const CablePoint &) const;
  Vec2 getVelocity(const CablePoint &) const;
  void applyForce(const CablePoint &, const Vec2 &);

  const std::vector<Particle> &getParticles() const { return particles; }
  const std::vector<Cable> &getCables() const { return cables; }

  const std::vector<Board> &getBoards() const { return boards; }
  BoardPose getBoardPose(const Board &) const;
  bool isCovered(const CablePoint &) const; // hidden behind a billboard

  void toggleWind() { windOn = !windOn; }
  bool getWindOn() const { return windOn; }

  void draw(UI &, const CableStyle &);

  static inline const double segmentLength = 0.5; // m
  static inline const double linearDensity = 4.0; // kg/m

private:
  int addParticle(const Vec2 &, double);
  void addCable(int, int, double, CableType);
  void addBoards(const std::vector<Vec2> &);
  void settle(double);
  void solveLink(const Link &, double);
  int randomAnchor();
  double windAt(const Vec2 &) const;
  double uniform(double, double);
  int uniformInt(int, int);
  static double sagDepth(double, double);

  std::vector<Particle> particles;
  std::vector<Link> links;
  std::vector<Link> bends; // soft links over two segments (bending)
  std::vector<Cable> cables;
  std::vector<Board> boards;
  std::vector<int> anchors; // particles on the buildings cables hang from
  std::vector<Vec2> anchorFrom, anchorTo;

  std::mt19937 rng;
  double halfWidth = 30, halfHeight = 20; // visible world extents
  double time = 0;
  bool windOn = true;
  bool bendOn = true;

  const Vec2 gravity{0, -9.81};
  const double damping = 0.25;       // velocity damping [1/s]
  // vines per 60 x 40 m of visible world (scaled with its area)
  const double referenceArea = 60 * 40;
  const int hangingCount = 28;       // free hanging vines
  const int drapedCount = 18;        // between two anchors
  const int tangleCount = 6;         // knotted into another cable
  const double boardMass = 60;       // kg
  const double boardGap = 1.5;       // m between boards and to the screen edge
  const double minSupport = 2.5;     // m from the anchors down to a board
  // cable lengths differ by this share of the width, the boards hang tilted
  const double minTilt = 0.05, maxTilt = 0.12;
  const int iterations = 2;          // constraint iterations per substep
  const double bendStiffness = 0.05; // [0, 1] per iteration
  const double windStrength = 0.6;   // m/s^2
  const double taut = 0.97;          // chord / length that pays out rope
  const double payOutSlack = 1.15;   // length / chord after paying out
  const double tiedSlack = 1.03;     // same for vines tied into a cable
  const double loopCheck = 0.5;      // s between self crossing checks
  const double unbendTime = 1;       // s without bending for a looped cable
  double loopTimer = 0;
};

#endif
