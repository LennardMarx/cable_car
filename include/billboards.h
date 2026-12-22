#ifndef BILLBOARDS_H
#define BILLBOARDS_H

#pragma once
#include "UI.h"
#include "cable_network.h"
#include "vec2.h"
#include <vector>

// signs with links hanging in the canopy: the rectangles are simulated by the
// cable network and drawn here, their texts are the html links with the class
// "billboard" in cable_car.html, which are laid over the rectangles
class Billboards {
public:
  Billboards(); // one billboard per link of the page

  const std::vector<Vec2> &getSizes() const { return sizes; } // [m]
  void draw(UI &, const CableNetwork &);
  // shapes in front of the billboards, drawn again above the html texts
  void drawOverlay(UI &, const CableNetwork &, const std::vector<RecordedShapes> &);

private:
  static std::vector<Vec2> corners(const Board &, const CableNetwork &);

  std::vector<Vec2> sizes;

  const double fontSize = 1.25;       // m
  const double charWidth = 0.6;       // of the font size (JetBrains Mono)
  const double padding = 0.8;         // m left and right of the text
  const double height = 2.6;          // m
};

#endif
