#include "../include/billboards.h"
#include <cstdio>
#include <string>

#ifdef __EMSCRIPTEN__
#include <emscripten.h>

// the page keeps its links in Module.billboards (see cable_car.html)
EM_JS(int, billboardCount, (), {
  return Module.billboards ? Module.billboards.length : 0;
});
EM_JS(int, billboardTextLength, (int i), {
  return Module.billboards[i].textContent.trim().length;
});
// center, size and font size in canvas pixels, angle clockwise in radians
EM_JS(void, placeBillboard,
      (int i, double x, double y, double w, double h, double angle, double font), {
  Module.placeBillboard(i, x, y, w, h, angle, font);
});
// size of the canvas, outlines of the billboards (svg path), one line per color:
// color, tab, svg path
EM_JS(void, placeOverlay, (int w, int h, const char *clip, const char *shapes), {
  Module.placeOverlay(w, h, UTF8ToString(clip), UTF8ToString(shapes));
});
#else
// no page in the native build: empty signs (home/, coding/, research/)
static const int nativeLengths[] = {5, 7, 9};
static int billboardCount() { return 3; }
static int billboardTextLength(int _i) { return nativeLengths[_i]; }
static void placeBillboard(int, double, double, double, double, double, double) {}
static void placeOverlay(int, int, const char *, const char *) {}
#endif

Billboards::Billboards() {
  for (int i = 0; i < billboardCount(); ++i)
    sizes.push_back({billboardTextLength(i) * charWidth * fontSize + 2 * padding,
                     height});
}

std::vector<Vec2> Billboards::corners(const Board &_board,
                                      const CableNetwork &_net) {
  BoardPose pose = _net.getBoardPose(_board);
  Vec2 half = _board.size / 2;
  std::vector<Vec2> points;
  for (Vec2 c : {Vec2(-half.x, half.y), Vec2(half.x, half.y),
                 Vec2(half.x, -half.y), Vec2(-half.x, -half.y)})
    points.push_back(pose.pos + c.rotated(pose.theta));
  return points;
}

void Billboards::draw(UI &_ui, const CableNetwork &_net) {
  const std::vector<Board> &boards = _net.getBoards();
  for (int i = 0; i < (int)boards.size(); ++i) {
    BoardPose pose = _net.getBoardPose(boards[i]);
    Vec2 size = boards[i].size;
    std::vector<Vec2> outline = corners(boards[i], _net);

    // nearly opaque, the text has to stay readable in front of the city
    _ui.setDrawColor(40, 40, 40, 225); // gruv-dark
    _ui.fillPolygon(outline);
    _ui.setAlpha(255);
    for (int k = 0; k < 4; ++k)
      _ui.drawThickLine(outline[k], outline[(k + 1) % 4], 2.5);

    // the link on top, screen y points down: the angle flips
    SDL_FPoint p = _ui.toScreen(pose.pos);
    placeBillboard(i, p.x, p.y, size.x * _ui.scale, size.y * _ui.scale,
                   -pose.theta, fontSize * _ui.scale);
  }
}

// the html texts lie above the canvas and would cover the pod in front of the
// billboards, so the page draws its shapes once more on top of them
void Billboards::drawOverlay(UI &_ui, const CableNetwork &_net,
                             const std::vector<RecordedShapes> &_shapes) {
  char text[64];
  std::string clip, lines;
  for (const Board &board : _net.getBoards()) {
    std::vector<Vec2> outline = corners(board, _net);
    for (int k = 0; k < 4; ++k) {
      SDL_FPoint p = _ui.toScreen(outline[k]);
      std::snprintf(text, sizeof(text), "%c%.1f %.1f", k == 0 ? 'M' : 'L', p.x, p.y);
      clip += text;
    }
    clip += 'Z';
  }
  for (const RecordedShapes &s : _shapes) {
    std::snprintf(text, sizeof(text), "rgba(%d,%d,%d,%.3f)\t", s.color.r,
                  s.color.g, s.color.b, s.color.a / 255.0);
    lines += text + s.path + '\n';
  }
  placeOverlay(_ui.sizeX, _ui.sizeY, clip.c_str(), lines.c_str());
}
