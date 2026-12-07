# Quaternius Casual Character 人物来源

作者：Paul Laulhé / Quaternius。作品为Ultimate Modular Men系列中的Casual（日常服装）人物，作者作品页 https://quaternius.com/packs/ultimatemodularcharacters.html 标CC0，说明11角色/24动画；作者本人在Poly Pizza公开的同系列Casual Character页 https://poly.pizza/m/kZ3DmIoGip 也明确Public Domain(CC0)、Animated、FBX/GLTF。本轮只固定这一名人物，未用模型得分选人。

实际可用源文件：quaternius/CasualCharacter.glb，1,430,660字节，SHA256 fea7e71271203e7073f1a073fa1208de7402df276f87f80e149bf7589b5d46b4。公开作者作品CDN：https://static.poly.pizza/90a9e2d4-053f-42f1-99a2-8f5e1180ea7f.glb 。原文件完整保留，没有编辑几何、骨架、材质或动画。通用CC0法律全文与作者网页声明快照一并保留；声明网页与法律全文不是伪造的上游随包LICENSE文件。

作者官网原Drive目录中Casual_2.gltf的下载返回HTTP200但内容是Quota exceeded错误HTML，本轮保留在quaternius/Casual_2.gltf作失败证据，**不能作为模型加载**。没有尝试绕过配额、登录或购买；改用作者本人公开作品站的GLB。未证明GLB与被配额阻断的Drive文件逐字节相同，只证明此次实际GLB的作者作品页/许可/下载绑定。

实际GLB：4个skin各62joint、10个primitive、85节点、24动画，buffer完整内嵌、无外部依赖，无Draco或meshopt压缩；没有图片纹理，以原PBR baseColor色材质表现衣服/肤色，各COLOR_0均为白色。不是写实高细节人物或织物贴图。作者预览可见正常人头/头发、灰色上衣、深色长裤和红鞋；本轮的原生场景外观仍由SIM/C-server/SYS验证。

固定步行动作为index22 `CharacterArmature|Walk`，原片段1.3333333730697632秒、多关节变化，按名称在推理前选择；不是原CesiumMan的2秒动作，因此后续B是整体资产对照，不能声称单独精细度因素的因果效果。原glTF右手+Y-up、米制，在完整node和skin逆bind矩阵下计算参考身高约1.823472918米；SIM统一到1.8m，前向轴须以骨架/中性开场证据确认，不能只凭文件名或预览猜测。4个skin/全部衣服和身体都必须纳入实际变形与几何绑定，不使用旧3273顶点模板。

许可：CC0-1.0，可复制、修改和再分发。署名不是强制，本库保留作者和来源便于追溯。CC0不提供商标、人格等额外权利保证。SDK、模型权重、其他网站设计/界面不随人物资产打包。原CesiumMan及其CC-BY/独立标识条款不因新人CC0而改变。

DATA不启动SDK、渲染、神经或物理；来源/结构检查不等于B素材可用或识别通过。坐标/身高/材质挂载/动画转换由SIM的新版本说明，实际四时刻开场和完整mesh几何由独立SYS核定。
