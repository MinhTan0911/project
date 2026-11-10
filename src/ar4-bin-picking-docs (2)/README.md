# AR4 6-DOF bin-picking — bộ tài liệu cho coding agent

Bộ này chứa spec và kế hoạch triển khai, chưa chứa node ROS hoặc firmware. Nội dung kỹ thuật dùng tiếng Anh để đưa trực tiếp vào task coding. Các tên package/topic nội bộ là **đề xuất**, không khẳng định repo hiện tại đã có chúng.

## Luồng chính đã rút gọn
RGB-D → lọc + ROI → **surface matching PPF + ICP** → kiểm tra pose/loại trùng
→ chọn mặt hút → kiểm tra va chạm/TF → thực thi.
Cần CAD hoặc point cloud mẫu của vật. Plane removal và segmentation **tắt mặc định**;
không triển khai thêm HSV classifier hoặc PCA pose estimator. File segmentation.md
chỉ là phương án dự phòng khi có dữ liệu chứng minh cần thiết.

## Dùng ngay
1. Giải nén và ghép nội dung thư mục này vào root repo ROS workspace. Nếu đã có AGENTS.md, hợp nhất quy tắc thay vì ghi đè. Không đặt thêm một bản AGENTS.md mâu thuẫn trong thư mục con.
2. Task đầu tiên: đối chiếu tên package/frame/joint với repo thực tế, điền docs/decisions.md. Chỉ đọc manifest và file cấu hình liên quan; chưa sửa thuật toán.
3. Triển khai từng phase trong một plan. Bắt đầu bằng interface tối thiểu và perception offline; chạy static picking trước moving picking.
4. Khi chuyển task, đưa phase + allowed paths + kết quả kiểm tra gần nhất; không dán lại toàn bộ hội thoại.

## Bản đồ tài liệu
- [Architecture](docs/architecture.md): ownership, luồng surface matching và ánh xạ stage cũ, execution modes.
- [Interfaces](docs/interfaces.md): proposed ROS contracts, timestamps, failures.
- [Frames](docs/frames.md): TF tree, transform math, eye-to-hand, suction TCP.
- [Decisions](docs/decisions.md): dữ liệu còn thiếu và gate bị chặn.
- [Testing](docs/testing.md): build/test scope, fixture và integration gates.
- Plans: [perception](docs/plans/perception.md), [segmentation tùy chọn](docs/plans/segmentation.md), [PPF](docs/plans/ppf.md), [motion](docs/plans/motion_planning.md), [hardware](docs/plans/hardware_interface.md), [moving pick](docs/plans/moving_pick.md).
- [Sources](docs/sources.md): tài liệu API chính thức và lưu ý distro drift.

## Prompt triển khai một phase
```text
Read AGENTS.md and docs/plans/perception.md, phase P1 only.
Inspect only src/ar4_perception/ and the specific interface definitions it uses.
Implement P1 completely, following its acceptance criteria. Do not redesign
other stages. If the proposed package does not exist, first map existing
packages and create only the package needed for P1.
Build/test the affected package and dependencies. Fix errors caused by this
change. Stop after P1. Report changed files, checks/results and blockers.
```

## Prompt debug giới hạn
```text
The ROI output is empty on the attached fixture. Inspect CropBox implementation,
its parameter YAML and the input frame contract only. Reproduce first; find the
cause before editing. Add one meaningful regression test and make the smallest
fix. Expand scope only if evidence identifies a dependency. Stop after checks pass.
```

## Prompt lập/sửa plan
```text
Read AGENTS.md and docs/plans/moving_pick.md. Analyze the supplied timing trace.
Do not edit production code. Determine whether the failure is in implementation,
frame conversion, time synchronization or interception assumptions. Revise only
the relevant plan and affected contract sections. Give migration and acceptance gates.
```

## Workflow model với Claude Code (cập nhật 2026-10-09)

Thay cho workflow Astra/Sol của Codex. Claude Code đọc `CLAUDE.md` (file này chỉ
import `AGENTS.md`), nên quy tắc vẫn nằm một chỗ. Nguyên tắc: dùng model rẻ nhất
làm tốt được việc; model của phiên chính tốn nhiều token nhất.

- Phiên chính việc thường ngày: `/model sonnet` (Sonnet 5.5).
- Lập plan, kiến trúc, review xuyên subsystem: `/model opus` (Opus 5.5), xong thì
  quay lại Sonnet.
- Sub-agent (định nghĩa trong `.claude/agents/`):
  - `ar4-implementer` — Sonnet, medium: triển khai + test một phase.
  - `ar4-build-fixer` — Haiku, low: sửa lỗi build nhỏ đã rõ nguyên nhân.
  - `ar4-investigator` — Opus, high: lỗi TF/protocol/concurrency/timing.
  - `Explore` — Haiku: tìm kiếm rộng, chỉ trả kết luận.
- Việc nhỏ làm trực tiếp, không spawn agent (mỗi agent khởi động lại từ đầu).
- `/clear` khi đổi phase, `/compact` khi phiên dài, `/cost` để đo thực tế.

Chi tiết tại [AGENTS.md của workspace](../../AGENTS.md).
