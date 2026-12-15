"""单人初始化规则与已验收的湖滨跟拍基线相同。"""


def select_person(request, frame, detections):
    people = sorted((d for d in detections if d["classId"] == 0),
                    key=lambda d: d["score"], reverse=True)
    if not people or (len(people) > 1 and people[0]["score"] - people[1]["score"] <= 1e-9):
        raise ValueError("首帧未选到唯一的高分人物")
    return dict(selectionId=request["selectionId"], logicalSubjectId="selected-person",
                streamId=frame["streamId"], frameIndex=0, initBoxPixels=people[0]["bboxPixels"],
                initializationSource="YOLO_detection")
