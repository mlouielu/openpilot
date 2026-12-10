#pragma once

#include <array>
#include <mutex>
#include <string>
#include <vector>

#include "tools/replay/replay.h"
#include <ncurses.h>

class ConsoleUI {
public:
  ConsoleUI(Replay *replay, const std::string &score_file = "");
  ~ConsoleUI();
  int exec();
  inline static const std::array speed_array = {0.2f, 0.5f, 1.0f, 2.0f, 4.0f, 8.0f};

private:
  void initWindows();
  void handleKey(char c);
  void displayHelp();
  void displayTimelineDesc();
  void updateTimeline();
  void updateSummary();
  void updateStatus();
  void pauseReplay(bool pause);
  void updateSize();
  void updateProgressBar();
  void logMessage(ReplyMsgType type, const std::string &msg);
  void loadScoreEvents(const std::string &path);
  void drawScoreBar(WINDOW *win, int row, int width);
  void seekToNextScoreEvent(double max_score);

  // events from tools/drive_score/drive_score.py --json
  struct ScoreEvent {
    uint64_t mono_start, mono_end;
    double score;
    char symbol;
    std::string text;
  };
  std::vector<ScoreEvent> score_events;  // sorted by start
  double scoreSeconds(uint64_t mono_time) const { return (double(mono_time) - double(replay->routeStartNanos())) / 1e9; }

  enum Status { Playing, Paused };
  enum Win { Title, Stats, Log, LogBorder, DownloadBar, Timeline, TimelineDesc, Help, CarState, Max};
  std::array<WINDOW*, Win::Max> w{};
  SubMaster sm;
  Replay *replay;
  int max_width, max_height;
  Status status = Status::Playing;

  std::mutex mutex;
  std::vector<std::pair<ReplyMsgType, std::string>> logs;
  uint64_t progress_cur = 0;
  uint64_t progress_total = 0;
  bool download_success = false;
};
