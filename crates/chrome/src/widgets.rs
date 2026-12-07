//! Small controls built from divs (gpui 0.2 has no built-in button, checkbox, slider or
//! text field), styled after a dark macOS sidebar.

use gpui::{
    div, prelude::*, px, relative, rgb, rgba, AnyElement, Context, CursorStyle, Div, ElementId, Hsla, IntoElement,
    Rgba, SharedString, Stateful, Window,
};
use std::rc::Rc;

pub const BG: u32 = 0x1c1c1f;
pub const CARD: u32 = 0x252529;
pub const BORDER: u32 = 0x38383e;
pub const FIELD_BG: u32 = 0x1a1a1d;
pub const TEXT: u32 = 0xe6e6e9;
pub const SECONDARY: u32 = 0x9a9aa1;
pub const ACCENT: u32 = 0x3b8eea;
pub const GREEN: u32 = 0x32d74b;
pub const ORANGE: u32 = 0xff9f0a;
pub const RED: u32 = 0xff453a;
pub const GRAY: u32 = 0x8e8e93;
pub const YELLOW: u32 = 0xffd60a;

pub fn color(hex: u32) -> Rgba {
    rgb(hex)
}

/// A titled group of rows ("Connection", "Device", …).
pub fn section(title: &'static str) -> Div {
    div().flex().flex_col().gap_1().child(
        div()
            .px_1()
            .pb_0p5()
            .text_xs()
            .font_weight(gpui::FontWeight::SEMIBOLD)
            .text_color(color(SECONDARY))
            .child(title.to_uppercase()),
    )
}

/// The rounded box a section's rows sit in.
pub fn card() -> Div {
    div().flex().flex_col().gap_2().p_3().rounded_lg().bg(color(CARD)).border_1().border_color(color(BORDER))
}

/// "Label ............ value"
pub fn labeled(label: impl Into<SharedString>, value: impl IntoElement) -> Div {
    div()
        .flex()
        .items_center()
        .justify_between()
        .gap_2()
        .min_h(px(22.))
        // The label gives way (ellipsis) so a long value never pushes past the card edge.
        .child(div().min_w_0().truncate().text_sm().text_color(color(SECONDARY)).child(label.into()))
        .child(div().flex_none().child(value))
}

pub fn value_text(s: impl Into<SharedString>) -> Div {
    div().text_sm().text_color(color(TEXT)).child(s.into())
}

pub fn caption(s: impl Into<SharedString>) -> Div {
    div().text_xs().text_color(color(SECONDARY)).child(s.into())
}

pub fn status_dot(hex: u32) -> Div {
    div().size(px(9.)).flex_none().rounded_full().bg(color(hex))
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum ButtonStyle {
    Normal,
    Primary,
}

pub fn button<V: 'static>(
    id: impl Into<ElementId>,
    label: impl Into<SharedString>,
    style: ButtonStyle,
    disabled: bool,
    cx: &Context<V>,
    on_click: impl Fn(&mut V, &mut Window, &mut Context<V>) + 'static,
) -> Stateful<Div> {
    let (bg, fg, hover) = match style {
        ButtonStyle::Primary => (ACCENT, 0xffffff, 0x4c9bf0),
        ButtonStyle::Normal => (0x3a3a40, TEXT, 0x46464d),
    };
    div()
        .id(id)
        .flex()
        .items_center()
        .justify_center()
        .px_3()
        .h(px(26.))
        .rounded_md()
        .text_sm()
        .bg(color(bg))
        .text_color(color(fg))
        .child(label.into())
        .when(disabled, |d| d.opacity(0.4))
        .when(!disabled, |d| {
            d.cursor(CursorStyle::PointingHand)
                .hover(move |s| s.bg(color(hover)))
                .active(|s| s.opacity(0.8))
                .on_click(cx.listener(move |this, _, window, cx| on_click(this, window, cx)))
        })
}

pub fn checkbox<V: 'static>(
    id: impl Into<ElementId>,
    label: impl Into<SharedString>,
    checked: bool,
    disabled: bool,
    cx: &Context<V>,
    on_toggle: impl Fn(&mut V, &mut Context<V>) + 'static,
) -> Stateful<Div> {
    div()
        .id(id)
        .flex()
        .items_center()
        .gap_2()
        .min_h(px(22.))
        .child(
            div()
                .size(px(15.))
                .flex_none()
                .flex()
                .items_center()
                .justify_center()
                .rounded_sm()
                .border_1()
                .border_color(color(if checked { ACCENT } else { 0x5a5a60 }))
                .bg(color(if checked { ACCENT } else { FIELD_BG }))
                .text_xs()
                .text_color(color(0xffffff))
                .when(checked, |d| d.child("✓")),
        )
        .child(div().text_sm().text_color(color(TEXT)).child(label.into()))
        .when(disabled, |d| d.opacity(0.4))
        .when(!disabled, |d| {
            d.cursor(CursorStyle::PointingHand).on_click(cx.listener(move |this, _, _, cx| on_toggle(this, cx)))
        })
}

/// A row of mutually exclusive options (like a segmented `Picker`).
pub fn segmented<V: 'static, T: Copy + PartialEq + 'static>(
    id: &'static str,
    options: &[(T, &'static str)],
    selected: T,
    disabled: bool,
    cx: &Context<V>,
    on_select: impl Fn(&mut V, T, &mut Context<V>) + 'static,
) -> Div {
    let on_select = Rc::new(on_select);
    let mut row = div()
        .flex()
        .flex_1()
        .p(px(2.))
        .gap(px(2.))
        .rounded_md()
        .bg(color(FIELD_BG))
        .border_1()
        .border_color(color(BORDER));
    for (i, (value, label)) in options.iter().copied().enumerate() {
        let is_selected = value == selected;
        let handler = on_select.clone();
        row = row.child(
            div()
                .id((id, i))
                .flex_1()
                .flex()
                .items_center()
                .justify_center()
                .h(px(22.))
                .px_2()
                .rounded_sm()
                .text_xs()
                .whitespace_nowrap()
                .text_color(color(if is_selected { 0xffffff } else { TEXT }))
                .when(is_selected, |d| d.bg(color(0x55555c)))
                .child(label)
                .when(!disabled && !is_selected, |d| {
                    d.cursor(CursorStyle::PointingHand)
                        .hover(|s| s.bg(color(0x303035)))
                        .on_click(cx.listener(move |this, _, _, cx| handler(this, value, cx)))
                }),
        );
    }
    row.when(disabled, |d| d.opacity(0.4))
}

pub fn progress_bar(fraction: f64) -> Div {
    div()
        .h(px(5.))
        .w_full()
        .rounded_full()
        .bg(color(FIELD_BG))
        .child(div().h_full().w(relative(fraction.clamp(0.0, 1.0) as f32)).rounded_full().bg(color(ACCENT)))
}

/// An indeterminate "working" bar.
pub fn busy_bar() -> Div {
    div()
        .h(px(5.))
        .w_full()
        .rounded_full()
        .bg(color(FIELD_BG))
        .child(div().h_full().w(relative(0.35)).ml(relative(0.32)).rounded_full().bg(color(ACCENT)).opacity(0.7))
}

/// A coloured line of status text (e.g. "Hold still — calibrating…").
pub fn status_line(hex: u32, text: impl Into<SharedString>) -> Div {
    div().flex().items_center().gap_1p5().text_xs().text_color(color(hex)).child(text.into())
}

pub fn banner(hex: u32, children: impl IntoIterator<Item = AnyElement>) -> Div {
    let tint: Hsla = rgba((hex << 8) | 0x26).into();
    div().flex().flex_col().gap_1().p_2().rounded_md().bg(tint).border_1().border_color(color(hex)).children(children)
}

pub fn divider() -> Div {
    div().h(px(1.)).w_full().bg(color(BORDER))
}
