extern const double kZeroDouble;

//集合类构造函数
template <typename T>
inline Set<T>::Set() {
	m_head = NULL;
}
//集合类构造函数
template <typename T>
inline Set<T>::Set(T min, T max) {
	//如果子区间有效，将子区间添加到头节点
	if(min < max) {
		m_head = new SubMathSet<T>(min, max);
		assert(m_head != NULL);
	}
	else {
		m_head = NULL;
	}
}
//给定区间的左边界或者右边界，构造集合
template <typename T>
inline Set<T>::Set(int boundary_type, T limit) {
	if(boundary_type == LEFT_BOUNDARY) {
		m_head = new SubMathSet<T>(kMinNegativeDbl, limit);
	}
	else {
		m_head = new SubMathSet<T>(limit, kMaxPositiveDbl);
	}
}
//复制构造函数
template <typename T>
inline Set<T>::Set(const Set<T>& set) {
	SubMathSet<T>* p_src = set.m_head;

	//首先复制m_head
	if(p_src != NULL) {
		m_head = new SubMathSet<T>(p_src->min, p_src->max);
	}
	else {
		m_head = NULL;
		return;
	}
	SubMathSet<T>* p_dest = m_head;

	//将源集合中的节点拷贝到目标集合中
	while((p_src = p_src->next) != NULL) {
		p_dest->next = new SubMathSet<T>(p_src->min, p_src->max);
		p_dest = p_dest->next;
	}
}
template <typename T>
//用已知节点构造集合
inline Set<T>::Set(const T nodes[], int node_num) {
	//node_num必须能被2整除
	assert(((node_num & (~1)) & 1) == 0);
	m_head = NULL;
	if(node_num > 0) {
		m_head = new SubMathSet<T>(nodes[0], nodes[1]);
	}
	SubMathSet<T>* p_cur = m_head;
	for(int i=2; i<node_num; i += 2) {
		p_cur->next = new SubMathSet<T>(nodes[i], nodes[i + 1]);
		p_cur = p_cur->next;
	}
}
//集合类析构函数
template <typename T>
inline Set<T>::~Set() {
	//清空集合中所有数据
	clear();
}
//给定子区间的边界值，增加一个子区间
template <typename T>
inline void Set<T>::add(T min, T max) {
	//首先判断子区间的边界是否有效
	if(min >= max) {
		return;
	}
	if(m_head != NULL) {
		//寻找集合中第一个节点node，使得node.max > min
		SubMathSet<T>* p_cur = m_head;
		SubMathSet<T>* p_prev = m_head;
		while ((p_cur != NULL) && (p_cur->max < min)) {
			p_prev = p_cur;
			p_cur = p_cur->next;
		}

		if(p_cur == NULL) {
			//如果不存在这样的节点，即p_node为零，直接将给定子区域加到集合的最后一个子区域后
			p_prev->next = new SubMathSet<T>(min, max);
		}
		else if(p_cur->min > max) {
			//当前节点的左边界大于新子区间的右边界，在节点前插入新的子区间
			SubMathSet<T>* p_node = new SubMathSet<T>(min, max);
			if(p_cur == m_head) {
				m_head = p_node;
			}
			else {
				p_prev->next = p_node;
			}
			p_node->next = p_cur;
		}
		else {
			//将当前的节点与新的子区间合并，并校验是否合并后的节点覆盖了之后的节点
			p_cur->min = ((p_cur->min < min) ? p_cur->min : min);
			p_cur->max = ((p_cur->max > max) ? p_cur->max : max);

			p_prev = p_cur;
			p_cur = p_cur->next;
			//检验下一个节点是否与合并后的区间有重叠，如果有重叠，再将下一个节点合并到当前区间
			while((p_cur != NULL) && (p_cur->min <= p_prev->max)) {
				p_prev->max = ((p_prev->max > p_cur->max) ? p_prev->max : p_cur->max);
				p_prev->next = p_cur->next;
				delete p_cur;
				p_cur = p_prev->next;
			}
		}
	}
	else {
		//当前集合为空集，直接将区间添加到集合第一个节点上
		m_head = new SubMathSet<T>(min, max);
	}
}
//给定区间的左边界或者右边界，将区间增加到集合中
template <typename T>
inline void Set<T>::add(int boundary_type, T limit) {
	if(boundary_type == LEFT_BOUNDARY) {
		if(limit != kMinNegativeDbl) {
			add(kMinNegativeDbl, limit);
		}
	}
	else {
		if(limit != kMaxPositiveDbl) {
			add(limit, kMaxPositiveDbl);
		}
	}
}
//集合赋值
template <typename T>
inline Set<T>& Set<T>::operator =(const Set<T>& set) {
	//首先清空集合中的所有数据
	clear();

	SubMathSet<T>* p_src = set.m_head;
	//首先复制m_head
	if(p_src != NULL) {
		m_head = new SubMathSet<T>(p_src->min, p_src->max);
	}
	else {
		return *this;
	}
	SubMathSet<T>* p_dest = m_head;

	//将源集合中的节点拷贝到目标集合中
	while((p_src = p_src->next) != NULL) {
		p_dest->next = new SubMathSet<T>(p_src->min, p_src->max);
		p_dest = p_dest->next;
	}
	return *this;
}
//判断两个集合是否相等
template <typename T>
inline bool Set<T>::operator ==(const Set<T>& set) const {
	//两个集合严格相等是指误差等于零时集合相等
	return equal(set);
}
//判断两个集合在一定的误差范围内是否相等
template <typename T>
inline bool Set<T>::equal(const Set<T>& set, T deviation) const {
	SubMathSet<T>* p_local = m_head;
	SubMathSet<T>* p_dest = set.m_head;

	while(p_local != NULL) {
		if(p_dest != NULL) {
			if((fabs(p_local->min - p_dest->min) <= deviation) && (fabs(p_local->max - p_dest->max) <= deviation)) {
				p_local = p_local->next;
				p_dest = p_dest->next;
			}
			else {
				return false;
			}
		}
		else {
			return false;
		}
	}
	//当p_local遍历完成时，p_dest也应该遍历完成；否则，两个集合的数目不相同
	if(p_dest == NULL) {
		return true;
	}
	return false;
}
//判断两个几何是否不相等
template <typename T>
inline bool Set<T>::operator !=(const Set<T>& set) const {
	if((*this) == set) {
		return false;
	}
	else {
		return true;
	}
}
//两个集合求交集
template <typename T>
inline Set<T> Set<T>::operator &(const Set<T>& set) const {
	//将当前集合的数据拷贝到交集中
	Set<T> intersection;

	SubMathSet<T>* p_left = m_head;		//表示第一个集合
	SubMathSet<T>* p_right =  set.m_head;	//表示第二个集合

	T min;
	T max;
	if(p_left != NULL) {
		//临时子区间的左边界，右边界
		min = p_left->min;
		max = p_left->max;
	}
	else {
		return *this;
	}

	//将目标集合中的节点区间增加到并集中
	while(p_right != NULL) {
		if(p_right->min > min) {
			min = p_right->min;
		}
		if(p_right->max < max) {
			max = p_right->max;
		}
		//如果两个子区间有交集，将相交区间添加到交集中
		if(min < max) {
			intersection.add(min, max);
			min = max;
		}
		//取两个子区间的最大值中的最小值，并根据那个子区间的最大值较小，其中的下一个子区间进行比较
		if(p_right->max < p_left->max) {
			p_right = p_right->next;
			max = p_left->max;
		}
		else {
			p_left = p_left->next;
			if(p_left == NULL) {
				break;
			}
			min = p_left->min;
			max = p_left->max;
		}
	}
	return intersection;
}
//两个集合求交集，交集存储在本地
template <typename T>
inline Set<T>& Set<T>::operator &=(const Set<T>& set) {
	SubMathSet<T>* p_head = m_head;		//将头节点保存
	SubMathSet<T>* p_left = p_head;		//表示第一个集合
	SubMathSet<T>* p_right =  set.m_head;	//表示第二个集合
	m_head = NULL;							//本地头节点清空

	T min;
	T max;
	if(p_left != NULL) {
		//临时子区间的左边界，右边界
		min = p_left->min;
		max = p_left->max;
	}
	else {
		return *this;
	}
	//将目标集合中的节点区间增加到并集中
	while(p_right != NULL) {
		if(p_right->min > min) {
			min = p_right->min;
		}
		if(p_right->max < max) {
			max = p_right->max;
		}
		//如果两个子区间有交集，将相交区间添加到交集中
		if(min < max) {
			add(min, max);
			min = max;
		}
		//取两个子区间的最大值中的最小值，并根据那个子区间的最大值较小，其中的下一个子区间进行比较
		if(p_right->max < p_left->max) {
			p_right = p_right->next;
			max = p_left->max;
		}
		else {
			p_left = p_left->next;
			if(p_left == NULL) {
				break;
			}
			min = p_left->min;
			max = p_left->max;
		}
	}

	SubMathSet<T>* p_node;
	//将原数据中的数据清空
	while(p_head != NULL) {
		p_node = p_head->next;
		delete p_head;
		p_head = p_node;
	}
	return *this;
}
//两个集合求并集
template <typename T>
inline Set<T> Set<T>::operator |(const Set<T>& set) const {
	//将当前集合的数据拷贝到交集中
	Set<T> union_set = *this;

	SubMathSet<T>* p_node =  set.m_head;
	//将目标集合中的节点区间增加到并集中
	while(p_node != NULL) {
		union_set.add(p_node->min, p_node->max);
		p_node = p_node->next;
	}
	return union_set;
}
//两个集合求并集
template <typename T>
inline Set<T>& Set<T>::operator |=(const Set<T>& set) {
	SubMathSet<T>* p_node =  set.m_head;
	//将目标集合中的节点区间增加到并集中
	while(p_node != NULL) {
		add(p_node->min, p_node->max);
		p_node = p_node->next;
	}
	return *this;
}
//集合求补集
template <typename T>
inline Set<T> Set<T>::operator ~() const {
	Set<T> complement;
	//首先处理头节点，即第一个子区间
	if(m_head != NULL) {
		//如果头节点不是从负无穷开始，则负无穷到头节点的左边界为其补集中的一个子区间
		if(m_head->min != kMinNegativeDbl) {
			complement.add(kMinNegativeDbl, m_head->min);
		}
	}
	else {	//集合为空集，其补集为全集
		return Set<T>(kMinNegativeDbl, kMaxPositiveDbl);
	}

	SubMathSet<T>* p_prev = m_head;
	SubMathSet<T>* p_cur = m_head->next;
	while(p_cur != NULL) {
		complement.add(p_prev->max, p_cur->min);
		p_prev = p_cur;
		p_cur = p_cur->next;
	}
	//处理最后一个节点，如果最后一个节点的右边界不为正无穷，则从右边界到正无穷为其补集的一个子区间
	if(p_prev->max != kMaxPositiveDbl) {
		complement.add(p_prev->max, kMaxPositiveDbl);
	}
	return complement;
}
//求集合在指定的集合中的补集
template <typename T>
inline Set<T> Set<T>::get_complement(const Set<T>& set) {
	SubMathSet<T>* p_local = m_head;
	SubMathSet<T>* p_dest = set.m_head;

	//集合的补集
	Set<T> complement;
	//如果p_dest为空集，则返回空集
	if(p_dest == NULL) {
		return complement;
	}

	//添加补集子区间的左边界
	T min = p_dest->min;
	while(p_dest != NULL) {
		//遍历p_local的子集，找到p_dest中被p_local包含的部分，并去除
		if(p_local != NULL) {
			//p_local和p_dest有交集时，应满足以下条件
			if((p_local->max) > min) {
				//如果p_local和p_dest比较在左边界有剩余子区间，将此子区间添加到补集中
				if(((p_local->min) > min)) {
					complement.add(min, p_local->min);
				}
				//如果p_local和p_dest比较在右边界有剩余子区间，将此子区间添加到补集中
				if((p_local->max) < (p_dest->max)) {
					//增加补集的下一个子集时以p_local的最大值为左边界
					min = p_local->max;
					//如果p_dest的右边界较大，则取p_local的下一个子区间进行比较
					p_local = p_local->next;
				}
				else {
					//如果p_local右边界较大，则取p_dest的下一个子区间进行比较
					p_dest = p_dest->next;
					if(p_dest != NULL) {
						//增加补集的下一个子集时以p_dest的最小值为左边界
						min = p_dest->min;
					}
				}
			}
			else {
				//取p_local的第一个与p_dest有交集的子区间，进行比较求补集
				p_local = p_local->next;
			}
		}
		else {
			//如果p_local合为空集，则直接将p_dest添加到补集中
			complement.add(min, p_dest->max);
			p_dest = p_dest->next;
			if(p_dest != NULL) {
				min = p_dest->min;
			}
		}
	}
	return complement;
}
//将集合平移
template <typename T>
inline Set<T>& Set<T>::operator +=(T data) {
	//首先处理第一个节点
	if(m_head != NULL) {
		if(m_head->min != kMinNegativeDbl) {
			m_head->min += data;
		}
		if(m_head->max != kMaxPositiveDbl) {
			m_head->max += data;
		}
	}
	else {
		return *this;
	}
	SubMathSet<T>* p_node = m_head->next;
	while(p_node != NULL) {
		p_node->min += data;
		if(p_node->max != kMaxPositiveDbl) {
			p_node->max += data;
		}
		p_node = p_node->next;
	}
	return *this;
}
/**
 * @brief 集合缩放
 * @param double ratio：集合缩放率
 * @return 缩放后的集合
 */
template <typename T>
inline Set<T>& Set<T>::operator /= (T ratio) {
	if(ratio > 0) {
		//首先处理第一个节点
		if(m_head != NULL) {
			m_head->min /= ratio;
			m_head->max /= ratio;
		}
		else {
			return *this;
		}
		SubMathSet<T>* p_node = m_head->next;
		while(p_node != NULL) {
			p_node->min /= ratio;
			p_node->max /= ratio;
			p_node = p_node->next;
		}
	}
	else {
		return *this;
	}
	return *this;
}
//将集合取反
template <typename T>
inline Set<T> Set<T>::operator -() {
	//首先将头节点取反
	SubMathSet<T>* p_prev = m_head;
	if(m_head == NULL) {
		return *this;
	}

	T min = m_head->min;
	m_head->min = - m_head->max;
	m_head->max = - min;
	//将第二个节点取反
	SubMathSet<T>* p_cur = p_prev->next;
	p_prev->next = NULL;
	if(p_cur == NULL) {
		return *this;
	}
	SubMathSet<T>* p_next = p_cur->next;
	while(p_next != NULL) {
		min = p_cur->min;
		//将区间的边界值取反
		p_cur->min = - p_cur->max;
		p_cur->max = - min;
		p_cur->next = p_prev;

		p_prev = p_cur;
		p_cur = p_next;
		p_next = p_next->next;
	}

	min = p_cur->min;
	p_cur->min = - p_cur->max;
	p_cur->max = - min;
	p_cur->next = p_prev;
	//将链表倒转
	m_head = p_cur;
	return *this;
}
//将集合中每个子集扩展指定的范围，范围可为正或负。为正表示集合空间扩展，为负表示集合空间收缩
template <typename T>
inline Set<T> Set<T>::enlarge(T extent) {
	//首先处理第一个节点
	if(m_head != NULL) {
		if(m_head->min != kMinNegativeDbl) {
			m_head->min -= extent;
		}
		if(m_head->max != kMaxPositiveDbl) {
			m_head->max += extent;
		}
	}
	else {
		return *this;
	}
	SubMathSet<T>* p_node;
	SubMathSet<T>* p_prev = m_head;
	bool is_m_head_set = false;		//因为第一个子集经过扩展之后可能被删除，用此变量表示是否找到一个子集充当m_head
	p_node = m_head->next;
	if(m_head->min >= m_head->max) {
		delete m_head;
		m_head = p_node;
		is_m_head_set = false;
	}
	else {
		is_m_head_set = true;
	}
	while(p_node != NULL) {
		p_node->min -= extent;
		if(p_node->max != kMaxPositiveDbl) {
			p_node->max += extent;
		}
		if(p_node->min >= p_node->max) {
			if(is_m_head_set) {
				p_prev->next = p_node->next;
			}
			else {
				m_head->next = p_node->next;
			}
			delete p_node;
			p_node = p_prev->next;
		}
		else {
			is_m_head_set = true;
			//如果扩展后两个子集有交集，则将这两个子集合并
			if(p_prev->max >= p_node->min) {
				p_prev->max = p_node->max;
				p_prev->next = p_node->next;
				delete p_node;
			}
			else {
				p_prev = p_node;
			}
			p_node = p_prev->next;
		}
	}
	return *this;
}
//判断子集关系，属于
template <typename T>
inline bool Set<T>::contained_by(const Set<T>& set) {
	SubMathSet<T>* p_local = m_head;
	SubMathSet<T>* p_dest = set.m_head;
	while(p_local != NULL) {
		if(p_dest == NULL) {
			return false;
		}
		if((p_local->min >= p_dest->min) && (p_local->max <= p_dest->max)) {
			p_local = p_local->next;
		}
		else {
			p_dest = p_dest->next;
		}
	}
	return true;
}
//判断子集关系，包含
template <typename T>
inline bool Set<T>::contain(const Set<T>& set) {
	SubMathSet<T>* p_local = m_head;
	SubMathSet<T>* p_dest = set.m_head;
	while(p_dest != NULL) {
		if(p_local == NULL) {
			return false;
		}
		//if((p_local->min <= p_dest->min) && (p_local->max >= p_dest->max)) {
		//dyb 2017.08.17 CNCC-421 “终点位置超出软限位”误告警
		if((p_local->min - kZeroDouble <= p_dest->min) && (p_local->max + kZeroDouble >= p_dest->max)) {
			p_dest = p_dest->next;
		}
		else {
			p_local = p_local->next;
		}
	}
	return true;
}
//获取子区间的节点数
template <typename T>
inline int Set<T>::get_node_num() {
	SubMathSet<T>* p_node = m_head;

	if(p_node == NULL) {
		return 0;
	}
	int node_num = 2;
	p_node = p_node->next;
	if(p_node != NULL) {
		while(p_node->next != NULL) {
			node_num += 2;
			p_node = p_node->next;
		}
		//正无穷不作为节点计算
		node_num += 2;
	}
	return node_num;
}
//获取子区间的节点
template <typename T>
inline void Set<T>::get_nodes(T nodes[]) {
	SubMathSet<T>* p_node = m_head;
	if(p_node == NULL) {
		return;
	}

	int node_index = 0;
	nodes[node_index++] = p_node->min;
	nodes[node_index++] = p_node->max;

	p_node = p_node->next;
	if(p_node != NULL) {
		while(p_node->next != NULL) {
			nodes[node_index++] = p_node->min;
			nodes[node_index++] = p_node->max;
			p_node = p_node->next;
		}
		nodes[node_index++] = p_node->min;
		nodes[node_index++] = p_node->max;
	}
}
//判断集合是否为空集
template <typename T>
inline bool Set<T>::is_empty() {
	return (m_head == NULL);
}
//清空集合中的数据
template <typename T>
inline void Set<T>::clear() {
	SubMathSet<T>* p_node;
	while(m_head != NULL) {
		p_node = m_head->next;
		delete m_head;
		m_head = p_node;
	}
	m_head = NULL;
}
//打印当前集合
template <typename T>
inline void Set<T>::print() const {
	SubMathSet<T>* p_node = m_head;
	if(m_head == NULL) {
		cout << "集合是空集！" << endl;
		return;
	}
	int count = 0;
	while(p_node->next != NULL) {
		cout << "(" << p_node->min << "," << p_node->max << ")" << ",";
		p_node = p_node->next;
		count++;
	}
	cout << "(" << p_node->min << "," << p_node->max << ")" << endl;
}
