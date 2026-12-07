#ifndef RENDERER_EXAMPLE_SLIDER_H
#define RENDERER_EXAMPLE_SLIDER_H

// A slider, which vui's widget set does not have. It is written the way vui's own widgets are
// (vui/ui/widgets.h): controlled, so the value lives in the parent and comes down as props, and a
// drag asks for a new value through `changed`, which the parent applies to its own state.

#include <vui/ui/ui.h>
#include <vui/ui/widgets.h>

#include <algorithm>
#include <cmath>

class slider_t;

struct slide_event_t
{
  const slider_t *source = nullptr;
  float value = 0;
};

class slider_t
{
public:
  struct props_t
  {
    float value = 0;
    float min = 0;
    float max = 1;
    // Equal steps along the track multiply the value rather than add to it: for a range that spans
    // orders of magnitude. `min` must then be above 0.
    bool logarithmic = false;
    // How long it is, in layout units.
    int width = 170;
    friend bool operator==(const props_t &, const props_t &) = default;
  };
  props_t props;
  vui::ui::event_source_t<slide_event_t> changed;

  [[nodiscard]] vui::ui::node_t view() const
  {
    namespace ui = vui::ui;
    const auto &theme = ui::theme();
    const int at = int(std::lround(fraction() * float(travel())));
    const bool lit = _track.hovered() || _track.held();
    return ui::box_t{.size = {props.width, height},
                     .color = {0, 0, 0, 0},
                     .events = _track,
                     .cursor = vui::cursor_t::resize_horizontal,
                     .align_x = ui::align_t::start,
                     .children = {ui::row_t{.align = ui::align_t::center,
                                            .children = {
                                              ui::box_t{.size = {at, rail}, .color = theme.accent, .radius = rail / 2.0f},
                                              ui::box_t{.size = {thumb, thumb},
                                                        .color = lit ? theme.accent_hovered : theme.text,
                                                        .radius = thumb / 2.0f,
                                                        .border_width = _track.focus_visible() ? 2.0f : 0.0f,
                                                        .border_color = theme.focus_ring},
                                              ui::box_t{.size = {travel() - at, rail}, .color = theme.control_hovered, .radius = rail / 2.0f},
                                            }}}};
  }

  vui::ui::behaviour_t behave(vui::ui::scope_t &scope)
  {
    namespace ui = vui::ui;
    auto drags = ui::subscribe<ui::drag_event_t>(_track);
    auto keys = ui::subscribe<vui::key_event_t>(_track);
    auto events = ui::merge(scope, drags, keys);
    while (auto event = co_await events)
    {
      if (event->index() == 0)
      {
        const auto &drag = std::get<0>(*event);
        if (drag.phase == ui::drag_phase_t::end)
          continue;
        // The thumb's middle follows the pointer. laid_out() rather than bounds(): the whole box,
        // also where something clips it.
        const double x = drag.position.x - _track.laid_out().x - thumb / 2.0;
        ask(float(std::clamp(x / travel(), 0.0, 1.0)), scope);
      }
      else
      {
        const auto &key = std::get<1>(*event);
        if (!key.pressed)
          continue;
        if (key.key == vui::key_t::left || key.key == vui::key_t::down)
          ask(std::max(0.0f, fraction() - key_step), scope);
        else if (key.key == vui::key_t::right || key.key == vui::key_t::up)
          ask(std::min(1.0f, fraction() + key_step), scope);
      }
    }
  }

  // It has the keyboard focus, and with it the arrow keys.
  [[nodiscard]] bool focused() const noexcept
  {
    return _track.focused();
  }

private:
  static constexpr int height = 20;
  static constexpr int thumb = 14;
  static constexpr int rail = 4;
  static constexpr float key_step = 0.02f;

  // How far the thumb's middle moves from one end to the other.
  [[nodiscard]] int travel() const
  {
    return std::max(props.width - thumb, 1);
  }

  // Where along the track the value is, 0 to 1.
  [[nodiscard]] float fraction() const
  {
    if (!(props.max > props.min))
      return 0;
    const float value = std::clamp(props.value, props.min, props.max);
    if (props.logarithmic)
      return std::log(value / props.min) / std::log(props.max / props.min);
    return (value - props.min) / (props.max - props.min);
  }

  void ask(float at, vui::ui::scope_t &scope)
  {
    const float value = props.logarithmic ? props.min * std::pow(props.max / props.min, at) : props.min + at * (props.max - props.min);
    vui::ui::emit(changed, slide_event_t{this, value}, scope);
  }

  vui::ui::pressable_t _track{vui::ui::focusable};
};

#endif // RENDERER_EXAMPLE_SLIDER_H
