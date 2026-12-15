/// @file       /src/dsf/utility/ThreadTuner.hpp
/// @brief      Defines the ThreadTuner class.
///
/// @details    This file contains the definition of the ThreadTuner class, which chooses
///             the number of threads of a job run over and over (the time step of a dynamics)
///             from the measured cost of its past runs.

#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace dsf {
  /// @brief Chooses the number of threads of a repeated job from its measured cost
  /// @details The job is run in windows of many repetitions; after each window the caller
  ///   gives its cost (e.g. the mean seconds per repetition) and gets the number of threads
  ///   of the next window. The tuner holds a base count and, now and then, tries the next
  ///   count up or down a ladder (1, 2, 3, 4, 6, 8, 12, 16, ...) for one window, between two
  ///   windows at the base count: it moves only if the trial beats the mean of the two, so
  ///   that a steady drift of the load is not mistaken for an effect of the count. Moving up
  ///   needs a clear gain, moving down none: on equal cost the fewer threads win. When the
  ///   cost of a window varies by more than these gains, a trial can also win by chance.
  ///   After a move the next count in the same direction is tried at once, to follow a load
  ///   that changes fast. Trials become rarer while they fail, and frequent again when the cost
  ///   of the base count changes (the load changed). The gains, the change of cost and the
  ///   rarest trials are set with setParameters.
  ///   The class has no clock and no threads of its own: it is plain bookkeeping.
  class ThreadTuner {
  public:
    /// @brief The parameters of the tuner (see setParameters)
    struct Parameters {
      /// @brief The relative gain a trial with more threads needs to become the base count,
      ///   in [0, 1)
      double upMargin{0.03};
      /// @brief The relative gain a trial with fewer threads needs to become the base count,
      ///   in [0, 1)
      double downMargin{0.};
      /// @brief The relative change of the base cost taken as a change of the load, positive
      double loadChange{0.25};
      /// @brief The most windows at the base count between two trials, at least one
      std::uint32_t maxPause{16};
    };

    /// @brief Construct a tuner for one thread: it never changes
    ThreadTuner() { reset(1, 1); }
    /// @brief Construct a tuner
    /// @param maxThreads The most threads the job may use
    /// @param startThreads The count to start from (moved onto the ladder)
    ThreadTuner(std::size_t const maxThreads, std::size_t const startThreads) {
      reset(maxThreads, startThreads);
    }

    /// @brief Set the parameters of the tuner
    /// @param parameters The parameters (see Parameters for their meaning and defaults)
    /// @details The base count and the past costs are kept: the parameters can change
    ///   between two windows.
    /// @throws std::invalid_argument if a margin is not in [0, 1), if the change of the load
    ///   is not positive or if the most windows between two trials are zero. The parameters
    ///   are then left as they were
    void setParameters(Parameters const& parameters) {
      if (!(parameters.upMargin >= 0. && parameters.upMargin < 1.) ||
          !(parameters.downMargin >= 0. && parameters.downMargin < 1.)) {
        throw std::invalid_argument("The margins of the step threads must be in [0, 1)");
      }
      if (!(parameters.loadChange > 0.)) {
        throw std::invalid_argument(
            "The change of the load of the step threads must be positive");
      }
      if (parameters.maxPause == 0) {
        throw std::invalid_argument(
            "The most windows between two trials of the step threads must be positive");
      }
      m_parameters = parameters;
      m_pause = std::min(m_pause, m_parameters.maxPause);
    }
    /// @brief Get the parameters of the tuner (see setParameters)
    inline Parameters const& parameters() const noexcept { return m_parameters; }

    /// @brief Start again, forgetting the past costs: the parameters are kept
    /// @param maxThreads The most threads the job may use (at least one is used)
    /// @param startThreads The count to start from: the highest step of the ladder not
    ///   above it is taken
    void reset(std::size_t maxThreads, std::size_t const startThreads) {
      maxThreads = std::max<std::size_t>(1, maxThreads);
      m_ladder.clear();
      // 1, 2, 3, 4, 6, 8, 12, 16, ...: steps of a factor 1.33 to 1.5
      for (std::size_t power{1}; power <= maxThreads; power *= 2) {
        m_ladder.push_back(power);
        if (power >= 2 && power + power / 2 <= maxThreads) {
          m_ladder.push_back(power + power / 2);
        }
      }
      if (m_ladder.back() != maxThreads) {
        m_ladder.push_back(maxThreads);
      }
      m_base = 0;
      while (m_base + 1 < m_ladder.size() && m_ladder[m_base + 1] <= startThreads) {
        ++m_base;
      }
      m_state = State::HOLD;
      m_direction = +1;
      m_pause = 1;
      m_held = 0;
      m_reference = 0.;
    }

    /// @brief Get the number of threads of the current window
    inline std::size_t threads() const noexcept {
      return m_ladder[m_state == State::TRIAL ? m_trial : m_base];
    }
    /// @brief Get the base count: the best one found so far
    inline std::size_t baseThreads() const noexcept { return m_ladder[m_base]; }
    /// @brief Get the counts the tuner chooses among, in ascending order
    inline std::vector<std::size_t> const& ladder() const noexcept { return m_ladder; }

    /// @brief Give the cost of the window just run with threads(), get the count of the next
    /// @param cost The cost of the window, e.g. its mean seconds per repetition. A cost that
    ///   is not positive is ignored: the count stays as it is
    /// @return The number of threads of the next window
    std::size_t update(double const cost) {
      if (!(cost > 0.) || m_ladder.size() == 1) {
        return threads();
      }
      switch (m_state) {
        case State::HOLD:
          if (m_reference > 0. && (cost > m_reference * (1. + m_parameters.loadChange) ||
                                   cost < m_reference * (1. - m_parameters.loadChange))) {
            // The load changed: what was learnt about the neighbours is out of date
            m_pause = 1;
            m_reference = cost;
          } else {
            // A running mean of the base cost, to tell a change of the load from noise
            m_reference = m_reference > 0. ? 0.5 * (m_reference + cost) : cost;
          }
          if (++m_held >= m_pause) {
            m_startTrial(cost);
          }
          break;
        case State::TRIAL:
          m_costTrial = cost;
          m_state = State::CONFIRM;
          break;
        case State::CONFIRM: {
          auto const margin{m_trial > m_base ? m_parameters.upMargin
                                             : m_parameters.downMargin};
          // The mean of the windows before and after the trial: what the base count would
          // have cost during the trial, if the load drifts steadily
          if (m_costTrial < (1. - margin) * 0.5 * (m_costBefore + cost)) {
            // The trial won: it is the base now
            m_base = m_trial;
            m_pause = 1;
            m_reference = m_costTrial;
            m_state = State::HOLD;
            m_held = 0;
            if (m_direction > 0 ? m_base + 1 < m_ladder.size() : m_base > 0) {
              // The next count in the same direction is tried at once. The trial just won
              // was a window at the new base count: it is the window before the next trial
              m_startTrial(m_costTrial);
            }
          } else {
            m_direction = -m_direction;
            m_pause =
                m_pause > m_parameters.maxPause / 2 ? m_parameters.maxPause : 2 * m_pause;
            m_reference = 0.5 * (m_reference + cost);
            m_state = State::HOLD;
            // This window was at the base count: it counts as held
            m_held = 1;
          }
          break;
        }
      }
      return threads();
    }

  private:
    enum class State : std::uint8_t {
      HOLD,    // at the base count
      TRIAL,   // at a neighbour of the base count, for one window
      CONFIRM  // back at the base count, for the window after the trial
    };

    Parameters m_parameters;
    std::vector<std::size_t> m_ladder;
    std::size_t m_base{0};  // Index in the ladder
    std::size_t m_trial{
        0};  // Index in the ladder, meaningful during a trial and its check
    State m_state{State::HOLD};
    int m_direction{+1};       // Direction of the next trial
    std::uint32_t m_pause{1};  // Windows to hold at the base count before the next trial
    std::uint32_t m_held{0};   // Windows held at the base count since the last trial
    double m_reference{0.};    // Running mean of the base cost
    double m_costBefore{0.};   // Cost of the base window before the trial
    double m_costTrial{0.};

    /// @brief Begin a trial of a neighbour of the base count, after a base window of this cost
    void m_startTrial(double const costBefore) {
      // At an end of the ladder only one direction is left
      if (m_base == 0) {
        m_direction = +1;
      } else if (m_base + 1 == m_ladder.size()) {
        m_direction = -1;
      }
      m_trial = m_direction > 0 ? m_base + 1 : m_base - 1;
      m_costBefore = costBefore;
      m_held = 0;
      m_state = State::TRIAL;
    }
  };
}  // namespace dsf
