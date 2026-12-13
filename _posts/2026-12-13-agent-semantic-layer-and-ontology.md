---
layout: post
title: "Agent 的语义层与 Ontology 工程——让上下文在 Agent 之间不死"
date: 2026-12-13 11:25:02 +0800
author: Tong
catalog: true
tags:
  - AI
  - Agents
  - Semantic-Layer
  - Ontology
description: "多 Agent 之间的语义层怎么做？Ontology 本体工程在 2026 年到底有没有用？从 MCP/A2A、Palantir、dbt、GraphRAG 到最小落地配方。"
lang: zh
ai_generated: true
ai_note: "本文由 AI（Claude）基于公开资料整理生成，仅供个人阅读、学习。关键来源见文末。"
---

## 引子：多 Agent 的瓶颈不是智能，而是「你说的客户和我说的客户是不是同一个」

Bob Young 说，agent 的协作不是通信问题，而是上下文分发问题：「怎样让 agent 恰到好处看到足够它完成任务的上下文。」

SagaSu 说，角色流水线里「信息在流转中死亡」：传过去的是结论，不是推理；意图衰减、假设丢失，最终「局部正确但整体漂移」。

把这两句话放在一起，会看到一个被大多数多 Agent 项目忽略的层：**语义层**。不是「怎么传」（MCP、A2A、消息队列），而是「传的东西是什么意思、是否合法、指向哪个实体、谁有权改」。

- 同一个词，不同 Agent 理解不同：「客户」是签约主体、付款方、还是使用者？「逾期」从哪天算？
- 同一个实体，不同系统 ID 不同：CRM 的 `customer_id`、ERP 的 `sold_to`、工单系统的 `account`。
- 同一个工件，格式与语义不稳定：自由文本交接 → 下一个 Agent 重新解释 → 误差累积。
- 同一个动作，权限与后果没有显式声明：谁能退款？额度多少？要不要审批？

语义层就是填补这个缺口的层。它不负责「怎么传」，而负责「传的东西是什么意思、是否合法、指向哪个实体、谁有权改」。

### 0.1 先拆词：语义层至少有三种含义

「语义层」是 2026 年被用得最乱的词之一。至少要先分开三件事，否则文章会写成浆糊：

| 含义 | 典型代表 | 解决什么 | 不解决什么 |
|---|---|---|---|
| **BI/指标语义层** | dbt Semantic Layer、Cube、AtScale、Snowflake semantic views、Databricks metric views、Microsoft Fabric IQ | 指标、维度、实体 join 的统一口径；让 BI/AI 对「营收」「活跃用户」得到同一计算 | Agent 动作、权限、跨域本体 |
| **知识/本体语义层** | RDF/OWL/SKOS 知识图谱、Palantir Foundry Ontology、GraphRAG/Graphiti、PROV-O | 概念、关系、约束、推理、provenance、时间有效性 | 传输、发现、运行时编排 |
| **Agent 协议语义层** | MCP 的 tool/resource schema、A2A 的 Agent Card/skill/message part、OpenAPI/JSON Schema | 调用契约、能力发现、参数校验、任务/工件交换 | 业务定义、实体消歧、领域约束 |

本文讨论的是三者的**交集**：Agent 之间为了完成任务，必须共享的五类定义——**实体、动作、权限、指标、上下文**。BI 语义层给你指标，知识/本体层给你实体与约束，Agent 协议层给你动作与调用契约；三者缺一，交接就会退化成「自由文本 + 重新解释」。

## 一、语义层的四层模型

| 层 | 内容 | 典型技术 | 回答的问题 | 成熟度 |
|---|---|---|---|---|
| L1 协议语义 | 工具/消息的结构与约束 | MCP tool schema、A2A Agent Card、OpenAPI、JSON Schema、structured outputs | 能不能调用？参数合不合法？ | 高（已有标准） |
| L2 数据/实体语义 | 实体、ID、指标、主数据 | canonical ID、entity resolution、schema registry、MDM、指标语义层（dbt/Cube/AtScale） | 我们说的是不是同一个东西？ | 中（依赖治理） |
| L3 任务/工件语义 | 交接物、状态、来源、版本 | typed artifacts、spec/runbook/progress 文件、provenance、版本控制 | 交接的是什么？依据是什么？ | 中低（多数团队缺失） |
| L4 领域/本体语义 | 概念、关系、约束、规则、推理 | RDF/OWL/SHACL/SKOS、知识图谱、GraphRAG、规则引擎 | 世界模型是什么？哪些推论合法？ | 低（重投入） |

大多数团队只做了 L1，然后抱怨「多 Agent 不可靠」。真正决定可靠性的是 **L2 + L3**；L4 只在术语歧义代价极高的领域（金融、医疗、合规、供应链）才值得重投入。

Google 的 ADK 上下文栈（2025-12-04）是 L1–L3 的一个工业级范例：

- **Working context**：每次模型调用的临时视图（指令、身份、选中的历史、工具输出、记忆、工件引用）；
- **Session**：持久的事件日志（消息、工具调用/结果、控制信号、错误），是事实来源；
- **Memory**：跨会话的可检索知识；
- **Artifacts**：命名、版本化的文件/对象，通过引用而不是粘贴进 prompt。

它的核心原则是「Context is a compiled view over a richer stateful system」：**上下文不是字符串拼接，而是对持久状态的一次编译。** 这句话应该写在每个多 Agent 项目的架构文档第一页。

### 1.1 2026 年的协议层：MCP 与 A2A 各管什么

很多团队把「语义层」等同于「选个协议」。但协议只解决 L1，不解决 L2–L4。2026 年的现状是：

| 协议/标准 | 2026 状态 | 解决什么 | 不解决什么 |
|---|---|---|---|
| **MCP** | 稳定版 2026-07-28，无状态核心重构：移除 initialize 握手和 Mcp-Session-Id，每个请求在 `_meta` 里带协议版本/能力；必须实现 `server/discover`；标准传输是 stdio + Streamable HTTP；OAuth 2.1 授权；扩展框架（Tasks、MCP Apps、Enterprise-Managed Authorization） | Agent 到工具/数据的调用、鉴权、发现 | 共享业务定义、实体身份、领域约束 |
| **A2A** | 稳定版 1.0.1（2026-05-28），Linux Foundation/AAIF 治理，150+ 组织；Agent Card 发现；JSON-RPC/gRPC/HTTP+JSON；任务、工件、长时任务、UI 协商；A2A-Version 协商 | Agent 到 Agent 的发现、任务委派、工件交换 | 领域本体、权限语义、数据一致性 |
| **JSON Schema / OpenAPI** | 成熟 | 参数与工件的结构校验 | 语义等价、实体消歧 |
| **SHACL / OWL** | W3C 标准 | 约束校验、推理、一致性检查 | 传输、发现、运行时编排 |
| **dbt Semantic Layer / Cube** | 成熟（指标语义层） | 指标、维度、实体 join 的统一口径 | Agent 动作、权限、跨域本体 |

一句话：**MCP 让 Agent 能调用工具，A2A 让 Agent 能互相委托，但它们都不保证「你说的 Customer 和我说的 Customer 是同一个」。** 后者才是语义层（L2–L4）的工作。

还有一层经常被忽略：**身份与代授权也是语义的一部分。** 2026 年的企业协议栈里，OAuth 2.1 仍是 Internet-Draft（draft-ietf-oauth-v2-1-18，2026-12-11），代授权用 RFC 8693 token exchange（`subject_token` 是谁、`actor_token` 是谁、嵌套 `act` 记录委托链）；Okta Agent SSO（2026-08-24 GA）、Microsoft Entra Agent ID、AWS AgentCore 的 SPIFFE 身份，都在把「谁在代表谁行动」变成可验证的语义。没有这一层，Agent 之间的权限边界就无法推理。

### 1.2 五类共享定义：语义层的「最小完备集」

不管用哪种技术，Agent 之间要共享的定义可以归为五类：

| 类型 | 回答的问题 | 2026 年的典型载体 | 缺失时的失败 |
|---|---|---|---|
| **实体** | 这是谁/什么？ | canonical ID、entity resolution、object types（Palantir/Fabric IQ）、GraphRAG/Graphiti 的实体消解 | 同一个客户被当成三个人；跨系统对不上账 |
| **动作** | 能做什么？ | MCP tool、A2A skill、Palantir action type、OpenAPI operation | 选错工具、参数非法、越权写入 |
| **权限** | 谁在代表谁、能做什么？ | OAuth 2.1 + RFC 8693、ODRL、OPA、Palantir security markings、Entra Agent ID | 权限蔓延、confused deputy、审计缺口 |
| **指标** | 这个数字怎么算？ | dbt/Cube/Snowflake/Databricks 语义层 | metric drift、报表打架、Agent 引用错数 |
| **上下文** | 这次该看什么？ | MCP resources、artifacts、blackboard、memory、provenance | 交接丢信息、context rot、重复劳动 |

这五类里，**实体和权限是最容易被低估的**。大多数团队把精力花在「动作」（工具调用）上，结果 Agent 能调工具，却不知道「这个客户是谁」「这个 Agent 能不能代表用户退款」。语义层的价值，恰恰在动作之前和之后。

## 二、Ontology 本体工程是什么（去玄学版）

### 2.1 定义

Ontology 是对某个领域概念化的**显式、形式化规格**（Gruber）。它通常包含：

- **类（Classes）**：Customer、Order、Refund、Contract……
- **属性（Properties）**：`order.customer`、`refund.amount`、`contract.effective_date`……
- **关系（Relations）**：Order → belongsTo → Customer；Refund → settles → Order……
- **约束/公理（Axioms）**：退款金额 ≤ 订单金额；一个订单一度只能有一个有效合同……
- **实例（Instances）**：具体的订单 #123、客户 A……

W3C 的 OWL 是这套思想的标准化语言：它是一种「计算逻辑语言」，可以验证知识的一致性，也可以把隐含知识显式化（W3C OWL 页面）。与之配套的还有 RDF（三元组）、RDFS（轻量 schema）、SHACL（约束校验）、SKOS（词表/分类）、SPARQL（查询）。上层本体（BFO/SUMO/DOLCE）适合需要严格对齐的行业；多数企业用 schema.org + 自定义轻量本体即可。

SHACL 值得单独提一句：它不是用来推理的，而是用来**校验**的——用 shapes graph 描述允许的数据形状，对 data graph 做验证，输出 `sh:conforms` 和 validation report（W3C Recommendation，2017-07-20）。它非常适合 Agent 场景：在工具调用前、工件交接时，先校验参数和状态是否合法，而不是等运行时才报错。OWL 负责「推出隐含知识」，SHACL 负责「挡住非法状态」，两者不是替代关系。

### 2.2 企业实践的两条路线

**重本体路线**：Palantir Foundry 的 Ontology 是代表。它把 Ontology 描述为「组织的操作层」「组织的数字孪生」，包含：

- **语义元素**：objects、properties、links；
- **动能元素**：actions、functions、dynamic security。

它不是简单的数据目录，而是把数据资产映射成业务对象、关系和可执行动作，再在之上做应用、权限和治理。对 Agent 来说，这套东西的价值是：对象有 canonical ID，关系有方向，动作有权限，Agent 不需要从原始表里猜「客户」是什么。

但这里要澄清一个常见误解：**Palantir 的 Ontology 不是 OWL/RDF 本体**，而是可操作的对象模型（object/link/action types + functions + security markings）；公开文档并不强调形式推理。它的优势在 action / security / lineage 层。另一个 2026 年的例子是 Microsoft Fabric IQ（预览）：把 ontology 做成「business context and semantic modeling layer」，包含 entity types、properties、relationships、rules（自然语言）、metrics（来自 Power BI DAX）、data bindings、namespaces、inheritance、version history。它更像「BI 语义层 + 对象模型」的混合体。

这说明企业语境里的「本体」常常不是学术意义上的描述逻辑本体，而是**可操作的对象图 + 权限 + 血缘**。形式化程度取决于你是否真的需要推理与约束证明。

**轻语义路线**：术语表 + canonical ID + JSON Schema/Protobuf + 指标定义（dbt Semantic Layer / Cube / AtScale）+ 数据契约。dbt 的 Semantic Layer 是典型：用 semantic model 定义实体（primary/foreign/unique/natural）、维度、度量；MetricFlow 在查询时解析 join，保证 BI/AI 消费者拿到同一套定义。它不追求 OWL 推理，但解决了「同一个指标在不同报表里算法不同」这个最常见的语义问题。

大多数企业应该从轻语义路线起步：成本低、可渐进、与现有数据栈兼容。只有当你需要跨系统推理、强约束校验、复杂合规证明时，才值得上 OWL/SHACL。

标准成熟度也值得看一眼：截至 2026-12-13，OWL 2（2012）、RDF 1.1/RDFS（2014）、SHACL 1.0（2017）、SKOS（2009）、SPARQL 1.1（2013）是稳定的 W3C Recommendation；RDF 1.2 是 Candidate Recommendation Draft（2026-11-16），SPARQL 1.2 和 SHACL 1.2 仍是 Working Draft（2026-12-11 / 2026-12-04）。生产系统应以稳定 Recommendation 为准，不要把草案特性当依赖。

### 2.3 对 Agent 的六个价值

1. **工具选择**：Agent 根据能力本体（capability ontology）选工具，而不是靠 tool description 的模糊语义。
2. **参数校验**：JSON Schema/SHACL 在调用前挡住非法参数与状态。
3. **实体消歧**：canonical ID + entity resolution，避免「同一个客户被当成三个人」。
4. **跨 Agent 路由**：按领域/能力/权限路由，而不是按角色名。
5. **权限与审计**：主体-动作-客体（subject-action-object）映射到本体，权限可推理、可审计。
6. **记忆一致性**：实体中心记忆（entity-centric memory）比纯 chunk 检索更能保持跨会话一致。

### 2.4 一个最小例子：退款

假设你有一个退款 Agent 和一个客服 Agent。没有语义层时，客服 Agent 把一段自由文本「这个客户说上周的订单要退 200 块」交给退款 Agent；退款 Agent 需要自己猜：哪个客户？哪个订单？200 块是人民币还是美元？订单状态允许退吗？已经退过多少？谁有权批准？

有语义层时，交接的是一个**类型化工件**：

```json
{
  "type": "RefundRequest",
  "version": "1.2",
  "order_id": "ord_8f3a...",
  "customer_id": "cus_2b91...",
  "amount": { "value": 20000, "currency": "CNY" },
  "reason_code": "DAMAGED_ITEM",
  "evidence_refs": ["artifact://ticket/123/photo-1"],
  "requested_by": "agent://support/42",
  "approval": null
}
```

背后是一个很小的本体：

- **实体**：Customer、Order、OrderLine、Refund、Payment；
- **关系**：Order → belongsTo → Customer；Refund → settles → Order；Refund → paidBy → Payment；
- **约束**：`refund.amount ≤ order.paid_amount - sum(existing_refunds)`；`order.status ∈ {paid, shipped, delivered}`；单笔超过 5,000 元需要人工审批；
- **动作**：`refund.create`、`refund.approve`、`refund.reject`，每个动作绑定权限与审计；
- **工具映射**：MCP 的 `get_order`、`get_refunds`、`create_refund`、`approve_refund` 分别对应哪个实体、哪个动作、什么权限。

退款 Agent 只拿到这个订单相关的切片，不需要知道客户的完整个人画像；客服 Agent 也不需要理解退款的全部规则。**语义层把「重新解释」变成了「校验 + 路由」。**

### 2.5 本体为什么会失败

本体项目最常见的失败原因不是技术，而是：

- **范围过大**：试图一次建模全公司，三年做不完；
- **没有 owner**：本体变成 IT 项目，业务不参与，术语失真；
- **过度形式化**：一上来就 OWL 推理机，维护成本高，业务看不懂；
- **与数据脱节**：本体很漂亮，但和 CRM/ERP 的字段对不上；
- **没有消费场景**：建完没人用，慢慢腐烂；
- **LLM 替代论**：认为「模型能自己理解」，于是不做任何共享定义，结果多 Agent 交接时歧义爆炸；
- **与 data mesh 冲突**：data mesh 明确拒绝「全局 canonical representation」，把领域语义下放给 domain team；企业级本体若没有 federated governance，很容易变成中央团队瓶颈。

务实的做法是反过来：**从一个高价值场景出发，先做能用的轻量语义层，用失败案例驱动演进。** 本体不是纪念碑，是产品。

## 三、LLM 时代的新方法：本体不必手搓

### 3.1 LLM 辅助建模

从文档、数据库 schema、工单、API 日志中抽取候选类/关系/术语，人类审核后入本体。传统本体工程需要专家访谈、 competency questions、反复迭代，周期以月计；LLM 可以把候选草稿的生成速度提高一个数量级，但**审核仍然必须由人做**——尤其是实体边界、权限和合规约束。

### 3.2 Ontology-grounded RAG / GraphRAG

Microsoft GraphRAG 是代表：它把语料切成 TextUnit，抽取实体、关系、关键声明，构建图，用 Leiden 算法聚类，再自底向上生成社区摘要；Global Search 用社区摘要回答「整个语料在讲什么」这类全局问题，Local Search 则从具体实体的邻居出发。它解决的是 baseline RAG「连接不起分散事实、回答不了整体性问题」的缺陷。

代价是：索引成本高、更新复杂、抽取质量依赖模型。它适合「跨文档、跨实体、需要多跳」的问题，不适合「单文档问答」这种简单场景。

### 3.3 Neuro-symbolic：LLM 负责模糊，本体负责硬约束

最务实的组合是：

- LLM 负责自然语言理解、实体链接、模糊匹配、候选生成；
- 本体/SHACL 负责硬约束、不变量、权限、审计；
- 两者通过「LLM 提议 → 规则校验 → 人工审核」的循环衔接。

这不是「谁替代谁」，而是「谁负责哪类错误」。LLM 擅长处理长尾语义，本体擅长保证「无论如何都不能违反」的约束。

证据也不支持「本体 vs embeddings」的二选一：GraphRAG 的论文说 vector RAG 在全局语料问题上失败；KAG 说向量相似度不能可靠反映推理相关性，对数值、时间关系、专家规则不敏感；但 GraphRAG、KAG、OG-RAG 都是 graph/ontology + vector/LLM 的混合系统。实际分工是：**embeddings 负责召回与泛化，ontology 负责约束与推理，LLM 负责把两者接起来。**

### 3.4 「Semantic layer for agents」产品

2025–2026 年出现了一批把指标层/本体层接给 Agent 的产品：Palantir AIP、dbt/Cube 的 Agent 接口、各类 knowledge graph 创业公司。选型时要区分「真语义层」和「换皮 RAG」：

- 真语义层：有显式的实体/关系/指标定义、版本、权限、血缘；
- 换皮 RAG：只是把文档切块塞进向量库，没有共享定义，也没有校验。

判断方法很简单：问它「同一个指标在两个 Agent 里算法不同时，系统能不能发现？」「同一个客户在两个系统里 ID 不同时，能不能消歧？」「Agent 越权调用工具时，能不能在语义层拦截？」三个问题有一个答不上来，就不是语义层。

## 四、最小落地配方

不要一上来就建全公司本体。按下面九步，从一个高价值领域开始：

1. **选领域**：订单/退款、合同、供应链、投研——术语歧义大、跨系统多、错误代价高。
2. **写能力问题**：20–50 个「系统必须能回答的问题」，例如「这个客户过去 90 天的退款率是多少？」「这份合同的有效期和终止条款是什么？」这决定本体边界。
3. **定义核心实体、关系、关键属性**：先做术语表（glossary），再做形式化。
4. **建立 canonical ID 与实体解析规则**：把 CRM/ERP/工单的 ID 映射进来。
5. **用 JSON Schema/Protobuf 约束工件**：需要强校验时加 SHACL。
6. **把工具/数据源映射到实体与动作**：每个 MCP tool 对应哪个 action、哪个客体、什么权限。
7. **上下文组装时注入相关子图**，而不是整库；这与博客的「渐进披露」一致。
8. **版本化、变更评审、与 eval 绑定**：用失败案例驱动本体演进。
9. **让 LLM 提议、人审核**：不要一开始上 OWL 推理机。

### 语义路由：把任务交给对的 Agent

多 Agent 之间最常被低估的动作是「路由」：这个任务该给谁？是继续现有会话、fork 一个新的，还是新建一个？博客提出用 LLM 比较「会话摘要」与「新任务」的相关性，而不是只用 embedding 相似度。落地可以分三步：

1. **能力注册表**：每个 Agent 维护一份语义 profile——擅长领域、可执行动作、权限、数据边界、SLA、当前负载。这份 profile 本身可以用轻量本体描述（domain / capability / action / permission）。
2. **硬约束过滤**：先用规则筛掉不满足权限、数据驻留、模型可用性、租户边界的候选；不要让 LLM 在违法/越权的选项里做选择。
3. **LLM 语义排序**：把任务摘要 + 约束 + 候选 profile 的**分层摘要**交给 LLM，让它在「高层摘要 → 细节」的渐进披露中做选择；embedding 只用于候选召回，不用于最终决策。输出三态：resume（继续现有会话）/ fork（复制上下文开分支）/ new（新建会话）。

路由决策要记录：任务、候选、选择、理由、结果。用这些轨迹做 eval，逐步把「路由准确率」「错派率」「交接后返工率」变成可优化指标。

### 共享工件与黑板：不要用聊天传递状态

博客反对「AI 社交平台」，主张黑板 + 渐进披露。工程上可以这样实现：

- **工件是交换单位**：JSON/Protobuf/Markdown，带 schema、版本、provenance（谁写的、基于什么、什么时候）。不要用自由文本当交接物。
- **黑板是三层存储**：append-only 事件日志（事实来源）+ 工件存储（文件/对象，按名字和版本寻址）+ 索引/摘要层（供检索和路由）。
- **读写通过工具**：Agent 用 MCP 工具读写黑板，而不是互相发消息；消息只传「指针 + 意图」，例如「请基于 artifact://refund/123 复核」。
- **渐进披露**：默认只给摘要和指针，Agent 需要细节时再拉取；这直接对应 Google ADK 的 working context / session / memory / artifacts 分层。
- **权限与审计**：工件级 ACL、敏感字段脱敏、全量读写审计；这比「agent 群聊」可控得多。

黑板不是新发明：1970 年代的 Hearsay-II 语音识别项目就用「结构化全局内存 + 独立知识源 + 控制组件」来做协作。今天的工程对应物是：

- **LangGraph**：checkpointer 持久化 thread 内 graph state（短期），store 持久化跨 thread 的应用数据（长期）；subgraph 有独立 checkpoint namespace，跨图共享要用 Store。
- **Graphiti/Zep**：episode 是不可变的事实来源，事实带 validity window，变更时 invalidate 而不是 delete；实体消解用 identity properties + 相似度阈值。
- **W3C 标准**：PROV-O 定义 Entity/Activity/Agent 与 `wasGeneratedBy`/`wasAttributedTo`/`used`；OWL-Time 定义 Instant/Interval 与 Allen 区间关系。provenance 和时间有效性可以直接复用，不必自造元数据。

一句话：**让 Agent 共享状态，而不是共享对话。** 对话是 lossy 的、烧 token 的、不可审计的；工件是可校验、可版本化、可回放的。

## 五、如何度量语义层的价值

| 机制 | 没有语义层 | 有语义层 | 可测指标 |
|---|---|---|---|
| 任务路由 | 按角色名/embedding 猜 | 按能力/领域/权限匹配 | 路由准确率、错派率 |
| 上下文交接 | 自由文本结论 | 类型化工件 + provenance | 交接后返工率、信息丢失率 |
| 实体一致性 | 同一客户多个 ID | canonical ID + 解析 | 实体重复率、冲突率 |
| 参数/状态 | 运行时才报错 | Schema/SHACL 前置校验 | 校验通过率、运行时错误率 |
| 权限 | 工具级粗粒度 | 主体-动作-客体细粒度 | 越权尝试拦截率 |
| 审计 | 聊天记录 | 工件-实体-来源链 | 可追溯率、审计耗时 |

## 六、结论

- **Ontology 不是多 Agent 的充分条件，而是上下文分发的必要条件之一。** 没有共享语义，Agent 越多，歧义越大、交接越贵。
- **不要为了「本体」而本体。** 先用轻量语义层解决三个最痛的问题：实体是谁、工件什么意思、谁能做什么。只有当歧义代价高到无法用 schema 解决时，才引入 OWL/推理。
- **两篇文章的接点**：文章一讲「谁持有上下文、谁做决策、持久还是临时」；文章二讲「上下文之间如何共享意义」。前者是组织架构，后者是语义契约。两者合起来，才是「多 Agent 能工作」的完整条件。

## 核心来源

- MCP Specification 2026-07-28. https://modelcontextprotocol.io/specification/2026-07-28/
- A2A Protocol Specification 1.0. https://a2a-protocol.org/latest/specification/
- W3C OWL 2. https://www.w3.org/OWL/
- W3C SHACL. https://www.w3.org/TR/shacl/
- W3C PROV-O. https://www.w3.org/TR/prov-o/
- W3C OWL-Time. https://www.w3.org/TR/owl-time/
- W3C SKOS. https://www.w3.org/TR/skos-reference/
- Palantir Foundry Ontology. https://www.palantir.com/docs/foundry/ontology/overview
- dbt Semantic Layer / semantic models. https://docs.getdbt.com/docs/build/semantic-models
- Microsoft GraphRAG. https://microsoft.github.io/graphrag/
- Graphiti (Zep). https://github.com/getzep/graphiti
- Google, Architecting efficient context-aware multi-agent framework, 2025-12-04. https://developers.googleblog.com/architecting-efficient-context-aware-multi-agent-framework-for-production/
- Kimi, Agent Harness, 2026-12-04. https://www.kimi.ai/zh-hans/resources/agent-harness
- Bob Young, X, 2026-12-12. https://x.com/PakYoungE/status/2131620398701965569
- SagaSu, 三省六部幻觉, 2026-04-14. https://x.com/sujingshen/status/2043898494818410731
- Ontology Development 101. https://protege.stanford.edu/publications/ontology_development/ontology101.pdf
- OOPS! Ontology Pitfall Scanner. https://oops.linkeddata.es/
- ODRL 2.2. https://www.w3.org/TR/odrl-model/
